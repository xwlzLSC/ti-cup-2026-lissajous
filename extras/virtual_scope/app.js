(function () {
  "use strict";

  const TAU = Math.PI * 2;
  const WAVE_NAMES = {
    sine: "正弦",
    square: "方波",
    triangle: "三角",
    sawUp: "上升锯齿",
    sawDown: "下降锯齿",
    scanSaw: "平滑扫描",
    pulseSaw: "脉冲锯齿",
    pulse: "脉冲",
    noise: "伪随机噪声",
    dc: "直流"
  };

  const SPARSE_PROBES = [20000, 5000, 1000];
  const MIN_RECOGNIZABLE_CYCLES = 0.9;

  const defaults = {
    x: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
    y: { waveform: "scanSaw", frequency: 20000, amplitude: 7.4, phase: 0, offset: 0, duty: 99 },
    windowMs: 0.05,
    persistence: 52,
    intensity: 82,
    lineWidth: 1.4,
    grid: true
  };

  const presets = {
    probe: defaults,
    diagonal: {
      x: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
      y: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
      windowMs: 0.02,
      persistence: 62,
      intensity: 84,
      lineWidth: 1.5,
      grid: true
    },
    circle: {
      x: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
      y: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 90, offset: 0, duty: 50 },
      windowMs: 0.02,
      persistence: 68,
      intensity: 84,
      lineWidth: 1.5,
      grid: true
    },
    eight: {
      x: { waveform: "sine", frequency: 100000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
      y: { waveform: "sine", frequency: 200000, amplitude: 8, phase: 0, offset: 0, duty: 50 },
      windowMs: 0.02,
      persistence: 68,
      intensity: 84,
      lineWidth: 1.5,
      grid: true
    }
  };

  const state = JSON.parse(JSON.stringify(defaults));
  state.running = true;
  state.activePreset = "probe";
  state.startTime = performance.now() / 1000;

  const probeState = {
    status: "ready",
    currentIndex: -1,
    pointsUsed: 0,
    estimate: null,
    runId: 0
  };

  const elements = {};
  const ids = [
    "scopeCanvas", "scopeStage", "runState", "pauseButton", "clearButton", "swapButton", "resetButton",
    "xWaveform", "xFrequency", "xAmplitude", "xPhase", "xOffset", "xDuty",
    "yWaveform", "yFrequency", "yAmplitude", "yPhase", "yOffset", "yDuty",
    "xAmplitudeValue", "xPhaseValue", "xOffsetValue", "xDutyValue",
    "yAmplitudeValue", "yPhaseValue", "yOffsetValue", "yDutyValue",
    "xShapeLabel", "yShapeLabel", "xSummary", "ySummary", "windowMs", "persistence",
    "intensity", "lineWidth", "gridToggle", "persistenceValue", "intensityValue", "lineWidthValue",
    "figureName", "lockStatus", "timeReadout", "sampleReadout", "traceModeReadout", "fpsReadout",
    "ratioMetric", "xVppMetric", "yVppMetric", "probeMetric", "probeMetricLabel",
    "pointMetric", "estimateMetric", "probeStatus", "autoProbeButton"
  ];
  ids.forEach((id) => { elements[id] = document.getElementById(id); });

  const canvas = elements.scopeCanvas;
  const context = canvas.getContext("2d", { alpha: false });
  const trailCanvas = document.createElement("canvas");
  const trailContext = trailCanvas.getContext("2d");
  let cssWidth = 0;
  let cssHeight = 0;
  let pixelRatio = 1;
  let clearRequested = true;
  let lastFrameTime = performance.now();
  let frameCounter = 0;
  let fpsTimestamp = lastFrameTime;
  let renderedSampleCount = 0;

  function cloneConfig(config) {
    return JSON.parse(JSON.stringify(config));
  }

  function wrap01(value) {
    return ((value % 1) + 1) % 1;
  }

  function pseudoNoise(value) {
    const n = Math.sin(value * 127.1 + 311.7) * 43758.5453;
    return wrap01(n) * 2 - 1;
  }

  function sampleWave(channel, time) {
    const phaseCycles = channel.frequency * time + channel.phase / 360;
    const fraction = wrap01(phaseCycles);
    const duty = Math.max(0.02, Math.min(0.995, channel.duty / 100));

    switch (channel.waveform) {
      case "sine":
        return Math.sin(TAU * phaseCycles);
      case "square":
        return fraction < duty ? 1 : -1;
      case "triangle":
        return 1 - 4 * Math.abs(fraction - 0.5);
      case "sawUp":
        return fraction * 2 - 1;
      case "sawDown":
        return 1 - fraction * 2;
      case "scanSaw": {
        if (fraction < duty) return (fraction / duty) * 2 - 1;
        const retrace = (fraction - duty) / (1 - duty);
        const smooth = retrace * retrace * retrace * (retrace * (retrace * 6 - 15) + 10);
        return 1 - smooth * 2;
      }
      case "pulseSaw":
        return fraction < duty ? (fraction / duty) * 2 - 1 : -1;
      case "pulse":
        return fraction < duty ? 1 : -1;
      case "noise":
        return pseudoNoise(Math.floor(phaseCycles * 32));
      case "dc":
      default:
        return 0;
    }
  }

  function formatFrequency(value) {
    if (value >= 1000000) return `${(value / 1000000).toFixed(3)} MHz`;
    if (value >= 1000) return `${(value / 1000).toFixed(3)} kHz`;
    return `${value.toFixed(value < 10 ? 1 : 0)} Hz`;
  }

  function signed(value, digits, unit) {
    const normalized = Math.abs(value) < 0.0001 ? 0 : value;
    return `${normalized > 0 ? "+" : ""}${normalized.toFixed(digits)}${unit}`;
  }

  function gcd(a, b) {
    let left = Math.abs(Math.round(a));
    let right = Math.abs(Math.round(b));
    while (right) {
      const next = left % right;
      left = right;
      right = next;
    }
    return left || 1;
  }

  function frequencyRatio() {
    const x = Math.max(0.1, state.x.frequency);
    const y = Math.max(0.1, state.y.frequency);
    const scale = 10;
    const divisor = gcd(x * scale, y * scale);
    const xPart = Math.round(x * scale / divisor);
    const yPart = Math.round(y * scale / divisor);
    if (xPart <= 128 && yPart <= 128) return `${yPart} : ${xPart}`;
    return `${(y / x).toFixed(4)} : 1`;
  }

  function relativePhase() {
    let phase = (state.y.phase - state.x.phase) % 360;
    if (phase > 180) phase -= 360;
    if (phase < -180) phase += 360;
    return phase;
  }

  function near(value, target, tolerance) {
    return Math.abs(value - target) <= tolerance;
  }

  function classifyFigure() {
    const ratio = state.y.frequency / Math.max(0.1, state.x.frequency);
    const phase = Math.abs(relativePhase());
    const equalAmplitude = Math.abs(state.x.amplitude - state.y.amplitude) <= 0.2;
    const bothSine = state.x.waveform === "sine" && state.y.waveform === "sine";

    if (state.x.waveform === "sine" && (state.y.waveform === "scanSaw" || state.y.waveform === "pulseSaw")) {
      return "稀疏测频扫描";
    }
    if (bothSine && near(ratio, 1, 0.0005)) {
      if (phase <= 3 || phase >= 177) return "对角线";
      if (near(phase, 90, 3) && equalAmplitude) return "圆";
      return "1:1 椭圆";
    }
    if (bothSine && near(ratio, 2, 0.001)) return "水平 ∞ 图形";
    if (bothSine && near(ratio, 0.5, 0.001)) return "垂直 ∞ 图形";
    return "自定义 XY 轨迹";
  }

  function waveformParameterLabel(channel) {
    if (channel.waveform === "scanSaw") return "有效线性扫描";
    if (channel.waveform === "pulseSaw") return "斜坡有效时间";
    if (channel.waveform === "square" || channel.waveform === "pulse") return "高电平占空";
    return "占空 / 斜坡";
  }

  function syncStateFromControls(channelName) {
    const prefix = channelName;
    const channel = state[channelName];
    channel.waveform = elements[`${prefix}Waveform`].value;
    channel.frequency = Math.max(0.1, Number(elements[`${prefix}Frequency`].value) || 0.1);
    channel.amplitude = Number(elements[`${prefix}Amplitude`].value);
    channel.phase = Number(elements[`${prefix}Phase`].value);
    channel.offset = Number(elements[`${prefix}Offset`].value);
    channel.duty = Number(elements[`${prefix}Duty`].value);
  }

  function syncControlsFromState() {
    ["x", "y"].forEach((channelName) => {
      const channel = state[channelName];
      elements[`${channelName}Waveform`].value = channel.waveform;
      elements[`${channelName}Frequency`].value = channel.frequency;
      elements[`${channelName}Amplitude`].value = channel.amplitude;
      elements[`${channelName}Phase`].value = channel.phase;
      elements[`${channelName}Offset`].value = channel.offset;
      elements[`${channelName}Duty`].value = channel.duty;
    });
    elements.windowMs.value = state.windowMs;
    elements.persistence.value = state.persistence;
    elements.intensity.value = state.intensity;
    elements.lineWidth.value = state.lineWidth;
    elements.gridToggle.checked = state.grid;
    updateReadouts();
    clearRequested = true;
  }

  function setActivePreset(name) {
    document.querySelectorAll(".preset-button").forEach((button) => {
      button.classList.toggle("active", button.dataset.preset === name);
    });
    state.activePreset = name;
  }

  function markCustom() {
    setActivePreset("");
  }

  function visibleProbeCycles() {
    return state.x.frequency / Math.max(0.1, state.y.frequency) * state.y.duty / 100;
  }

  function cancelSparseProbe(clearEstimate) {
    probeState.runId += 1;
    probeState.status = clearEstimate || probeState.estimate === null ? "ready" : "locked";
    if (clearEstimate) {
      probeState.currentIndex = -1;
      probeState.pointsUsed = 0;
      probeState.estimate = null;
    }
  }

  function updateProbeUi() {
    const statusText = probeState.status === "measuring"
      ? `MEASURE ${probeState.currentIndex + 1}`
      : probeState.status === "locked" ? "LOCKED" : "READY";
    elements.probeStatus.textContent = statusText;
    elements.probeStatus.classList.toggle("locked", probeState.status === "locked");
    elements.pointMetric.textContent = `${probeState.pointsUsed} / ${SPARSE_PROBES.length}`;
    elements.estimateMetric.textContent = probeState.estimate === null
      ? "--"
      : formatFrequency(probeState.estimate);
    elements.autoProbeButton.disabled = probeState.status === "measuring";
    elements.autoProbeButton.textContent = probeState.status === "measuring"
      ? `识别中 ${probeState.currentIndex + 1}/${SPARSE_PROBES.length}`
      : "▶ 运行识别";

    document.querySelectorAll(".probe-chip").forEach((chip) => {
      const index = Number(chip.dataset.probeIndex);
      chip.classList.toggle("active", probeState.status === "measuring" && index === probeState.currentIndex);
      chip.classList.toggle("done", probeState.status === "locked" && index <= probeState.currentIndex);
    });
  }

  function updateReadouts() {
    ["x", "y"].forEach((channelName) => {
      const channel = state[channelName];
      elements[`${channelName}AmplitudeValue`].textContent = `${channel.amplitude.toFixed(1)} div`;
      elements[`${channelName}PhaseValue`].textContent = signed(channel.phase, 0, "°");
      elements[`${channelName}OffsetValue`].textContent = signed(channel.offset, 1, " div");
      elements[`${channelName}DutyValue`].textContent = `${channel.duty.toFixed(0)}%`;
      elements[`${channelName}ShapeLabel`].childNodes[0].nodeValue = `${waveformParameterLabel(channel)} `;
      elements[`${channelName}Summary`].textContent = `${WAVE_NAMES[channel.waveform]} · ${formatFrequency(channel.frequency)}`;
    });

    elements.persistenceValue.textContent = `${state.persistence.toFixed(0)}%`;
    elements.intensityValue.textContent = `${state.intensity.toFixed(0)}%`;
    elements.lineWidthValue.textContent = `${state.lineWidth.toFixed(1)} px`;
    elements.figureName.textContent = classifyFigure();
    elements.timeReadout.textContent = `SPAN ${state.windowMs.toFixed(state.windowMs < 1 ? 2 : 1)} ms`;
    elements.sampleReadout.textContent = `${renderedSampleCount || 1800} DRAW`;
    elements.traceModeReadout.textContent = state.persistence > 0 ? "PERSIST" : "LIVE";
    elements.ratioMetric.textContent = frequencyRatio();
    elements.xVppMetric.textContent = `${state.x.amplitude.toFixed(1)} div`;
    elements.yVppMetric.textContent = `${state.y.amplitude.toFixed(1)} div`;

    const probeActive = state.x.waveform === "sine" &&
      (state.y.waveform === "scanSaw" || state.y.waveform === "pulseSaw");
    if (probeActive) {
      elements.probeMetricLabel.textContent = "有效扫描周期数";
      elements.probeMetric.textContent = visibleProbeCycles().toFixed(2);
    } else {
      elements.probeMetricLabel.textContent = "相位差 Y-X";
      elements.probeMetric.textContent = signed(relativePhase(), 0, "°");
    }

    updateProbeUi();

    if (probeActive) {
      elements.lockStatus.textContent = probeState.status === "locked" ? "FREQ LOCK" : "PROBE";
      elements.lockStatus.classList.remove("drift");
    } else {
      const ratio = state.y.frequency / Math.max(0.1, state.x.frequency);
      const coherent = Math.abs(ratio - Math.round(ratio)) < 0.0005 ||
        Math.abs(1 / ratio - Math.round(1 / ratio)) < 0.0005;
      elements.lockStatus.textContent = coherent ? "COHERENT" : "DRIFT";
      elements.lockStatus.classList.toggle("drift", !coherent);
    }
  }

  function applyPreset(name) {
    const preset = cloneConfig(presets[name]);
    const inputFrequency = state.x.frequency;
    const inputAmplitude = state.x.amplitude;

    if (name === "probe") {
      cancelSparseProbe(true);
      state.x = { ...defaults.x, frequency: inputFrequency, amplitude: inputAmplitude };
      state.y = cloneConfig(defaults.y);
      state.windowMs = 1000 / state.y.frequency;
    } else {
      const targetFrequency = probeState.estimate || inputFrequency;
      cancelSparseProbe(false);
      if (probeState.estimate !== null) probeState.status = "locked";
      state.x = { ...preset.x, frequency: inputFrequency, amplitude: inputAmplitude };
      state.y = {
        ...preset.y,
        frequency: targetFrequency * (name === "eight" ? 2 : 1),
        amplitude: inputAmplitude
      };
      state.windowMs = Math.max(0.005, Math.min(1000, 2000 / inputFrequency));
    }
    state.persistence = preset.persistence;
    state.intensity = preset.intensity;
    state.lineWidth = preset.lineWidth;
    state.grid = preset.grid;
    state.startTime = performance.now() / 1000;
    setActivePreset(name);
    syncControlsFromState();
  }

  function resetAll() {
    cancelSparseProbe(true);
    const initial = cloneConfig(defaults);
    state.x = initial.x;
    state.y = initial.y;
    state.windowMs = initial.windowMs;
    state.persistence = initial.persistence;
    state.intensity = initial.intensity;
    state.lineWidth = initial.lineWidth;
    state.grid = initial.grid;
    state.startTime = performance.now() / 1000;
    setActivePreset("probe");
    syncControlsFromState();
  }

  function wait(milliseconds) {
    return new Promise((resolve) => window.setTimeout(resolve, milliseconds));
  }

  async function runSparseProbe() {
    cancelSparseProbe(true);
    const runId = probeState.runId;
    probeState.status = "measuring";
    state.x.waveform = "sine";
    state.y = cloneConfig(defaults.y);
    state.persistence = defaults.persistence;
    state.lineWidth = defaults.lineWidth;
    setActivePreset("probe");

    for (let index = 0; index < SPARSE_PROBES.length; index += 1) {
      if (runId !== probeState.runId) return;
      probeState.currentIndex = index;
      probeState.pointsUsed = index + 1;
      state.y.frequency = SPARSE_PROBES[index];
      state.windowMs = 1000 / state.y.frequency;
      state.startTime = performance.now() / 1000;
      syncControlsFromState();
      await wait(550);
      if (runId !== probeState.runId) return;

      const cycles = visibleProbeCycles();
      if (cycles >= MIN_RECOGNIZABLE_CYCLES || index === SPARSE_PROBES.length - 1) {
        const recognizedCycles = Math.round(cycles * 100) / 100;
        const estimate = recognizedCycles * state.y.frequency / (state.y.duty / 100);
        probeState.estimate = Math.max(1000, Math.min(100000, Math.round(estimate / 100) * 100));
        probeState.status = "locked";
        updateReadouts();
        clearRequested = true;
        return;
      }
    }
  }

  function resizeCanvas() {
    const rect = elements.scopeStage.getBoundingClientRect();
    const width = Math.max(320, Math.round(rect.width));
    const height = Math.max(240, Math.round(rect.height));
    const nextRatio = Math.min(2, window.devicePixelRatio || 1);
    if (width === cssWidth && height === cssHeight && nextRatio === pixelRatio) return;

    cssWidth = width;
    cssHeight = height;
    pixelRatio = nextRatio;
    canvas.width = Math.round(width * pixelRatio);
    canvas.height = Math.round(height * pixelRatio);
    trailCanvas.width = canvas.width;
    trailCanvas.height = canvas.height;
    context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
    trailContext.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
    clearRequested = true;
  }

  function clearTrail() {
    trailContext.save();
    trailContext.setTransform(1, 0, 0, 1, 0, 0);
    trailContext.clearRect(0, 0, trailCanvas.width, trailCanvas.height);
    trailContext.restore();
    clearRequested = false;
  }

  function drawGrid() {
    context.fillStyle = "#04090b";
    context.fillRect(0, 0, cssWidth, cssHeight);
    if (!state.grid) return;

    const padX = cssWidth * 0.045;
    const padY = cssHeight * 0.055;
    const plotWidth = cssWidth - padX * 2;
    const plotHeight = cssHeight - padY * 2;

    context.save();
    context.lineWidth = 1;
    for (let index = 0; index <= 50; index += 1) {
      const x = padX + plotWidth * index / 50;
      context.strokeStyle = index % 5 === 0 ? "rgba(75, 100, 108, 0.44)" : "rgba(55, 74, 81, 0.18)";
      context.beginPath();
      context.moveTo(x, padY);
      context.lineTo(x, padY + plotHeight);
      context.stroke();
    }
    for (let index = 0; index <= 40; index += 1) {
      const y = padY + plotHeight * index / 40;
      context.strokeStyle = index % 5 === 0 ? "rgba(75, 100, 108, 0.44)" : "rgba(55, 74, 81, 0.18)";
      context.beginPath();
      context.moveTo(padX, y);
      context.lineTo(padX + plotWidth, y);
      context.stroke();
    }

    context.strokeStyle = "rgba(105, 135, 143, 0.62)";
    context.beginPath();
    context.moveTo(padX + plotWidth / 2, padY);
    context.lineTo(padX + plotWidth / 2, padY + plotHeight);
    context.moveTo(padX, padY + plotHeight / 2);
    context.lineTo(padX + plotWidth, padY + plotHeight / 2);
    context.stroke();

    context.strokeStyle = "rgba(120, 145, 151, 0.5)";
    context.strokeRect(padX, padY, plotWidth, plotHeight);
    context.restore();
  }

  function traceCoordinates(time, geometry) {
    const xValue = sampleWave(state.x, time) * state.x.amplitude / 2 + state.x.offset;
    const yValue = sampleWave(state.y, time) * state.y.amplitude / 2 + state.y.offset;
    return {
      x: geometry.centerX + xValue * geometry.pixelsPerDivX,
      y: geometry.centerY - yValue * geometry.pixelsPerDivY
    };
  }

  function drawTrace(nowSeconds) {
    const padX = cssWidth * 0.045;
    const padY = cssHeight * 0.055;
    const plotWidth = cssWidth - padX * 2;
    const plotHeight = cssHeight - padY * 2;
    const geometry = {
      centerX: padX + plotWidth / 2,
      centerY: padY + plotHeight / 2,
      pixelsPerDivX: plotWidth / 10,
      pixelsPerDivY: plotHeight / 8
    };
    const duration = Math.max(0.00001, state.windowMs / 1000);
    const maxFrequency = Math.max(state.x.frequency, state.y.frequency);
    const cycles = Math.max(1, duration * maxFrequency);
    const sampleCount = Math.max(1800, Math.min(16000, Math.ceil(cycles * 96)));
    const timeBase = state.running ? nowSeconds : state.startTime;
    const start = timeBase - duration;
    renderedSampleCount = sampleCount;

    if (state.running) {
      const fade = state.persistence <= 0 ? 1 : Math.max(0.006, (100 - state.persistence) / 520);
      trailContext.save();
      trailContext.globalCompositeOperation = "destination-out";
      trailContext.fillStyle = `rgba(0, 0, 0, ${fade})`;
      trailContext.fillRect(0, 0, cssWidth, cssHeight);
      trailContext.restore();
    }

    trailContext.save();
    trailContext.beginPath();
    trailContext.rect(padX, padY, plotWidth, plotHeight);
    trailContext.clip();
    trailContext.beginPath();
    for (let index = 0; index < sampleCount; index += 1) {
      const fraction = index / (sampleCount - 1);
      const point = traceCoordinates(start + duration * fraction, geometry);
      if (index === 0) trailContext.moveTo(point.x, point.y);
      else trailContext.lineTo(point.x, point.y);
    }
    const opacity = Math.max(0.2, state.intensity / 100);
    trailContext.lineWidth = state.lineWidth;
    trailContext.lineJoin = "round";
    trailContext.lineCap = "round";
    trailContext.strokeStyle = `rgba(44, 230, 223, ${opacity})`;
    trailContext.shadowColor = `rgba(75, 255, 244, ${opacity * 0.75})`;
    trailContext.shadowBlur = 7;
    trailContext.stroke();
    trailContext.restore();

    context.drawImage(trailCanvas, 0, 0, trailCanvas.width, trailCanvas.height, 0, 0, cssWidth, cssHeight);
  }

  function renderFrame(timestamp) {
    resizeCanvas();
    if (clearRequested) clearTrail();
    drawGrid();
    drawTrace(timestamp / 1000);

    frameCounter += 1;
    if (timestamp - fpsTimestamp >= 500) {
      const fps = Math.round(frameCounter * 1000 / (timestamp - fpsTimestamp));
      elements.fpsReadout.textContent = String(Math.min(99, fps));
      elements.sampleReadout.textContent = `${renderedSampleCount} DRAW`;
      frameCounter = 0;
      fpsTimestamp = timestamp;
    }
    lastFrameTime = timestamp;
    requestAnimationFrame(renderFrame);
  }

  function bindChannel(channelName) {
    ["Waveform", "Frequency", "Amplitude", "Phase", "Offset", "Duty"].forEach((suffix) => {
      const input = elements[`${channelName}${suffix}`];
      input.addEventListener("input", () => {
        cancelSparseProbe(true);
        syncStateFromControls(channelName);
        markCustom();
        updateReadouts();
        if (!state.running) clearRequested = true;
      });
      input.addEventListener("change", () => {
        syncStateFromControls(channelName);
        updateReadouts();
      });
    });
  }

  bindChannel("x");
  bindChannel("y");

  document.querySelectorAll(".preset-button").forEach((button) => {
    button.addEventListener("click", () => applyPreset(button.dataset.preset));
  });

  elements.autoProbeButton.addEventListener("click", runSparseProbe);

  elements.pauseButton.addEventListener("click", () => {
    state.running = !state.running;
    if (!state.running) state.startTime = lastFrameTime / 1000;
    else state.startTime = performance.now() / 1000;
    elements.runState.textContent = state.running ? "RUN" : "HOLD";
    elements.pauseButton.textContent = state.running ? "Ⅱ" : "▶";
    elements.pauseButton.setAttribute("aria-label", state.running ? "暂停" : "运行");
    elements.pauseButton.title = state.running ? "暂停" : "运行";
    document.querySelector(".run-indicator").classList.toggle("paused", !state.running);
  });

  elements.clearButton.addEventListener("click", () => { clearRequested = true; });

  elements.swapButton.addEventListener("click", () => {
    cancelSparseProbe(true);
    const temporary = state.x;
    state.x = state.y;
    state.y = temporary;
    markCustom();
    syncControlsFromState();
  });

  elements.resetButton.addEventListener("click", resetAll);

  elements.windowMs.addEventListener("input", () => {
    state.windowMs = Math.max(0.005, Number(elements.windowMs.value) || 0.005);
    markCustom();
    updateReadouts();
    clearRequested = true;
  });

  elements.persistence.addEventListener("input", () => {
    state.persistence = Number(elements.persistence.value);
    updateReadouts();
  });

  elements.intensity.addEventListener("input", () => {
    state.intensity = Number(elements.intensity.value);
    updateReadouts();
  });

  elements.lineWidth.addEventListener("input", () => {
    state.lineWidth = Number(elements.lineWidth.value);
    updateReadouts();
  });

  elements.gridToggle.addEventListener("change", () => {
    state.grid = elements.gridToggle.checked;
    updateReadouts();
  });

  window.addEventListener("resize", resizeCanvas);
  new ResizeObserver(resizeCanvas).observe(elements.scopeStage);
  syncControlsFromState();
  requestAnimationFrame(renderFrame);
})();
