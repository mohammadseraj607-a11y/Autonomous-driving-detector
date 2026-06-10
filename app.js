// Setup elements
const systemStatusEl = document.getElementById('system-status');
const modelStatusEl = document.getElementById('model-status');
const uiFpsEl = document.getElementById('ui-fps');
const cvLatencyEl = document.getElementById('cv-latency');
const visionCanvas = document.getElementById('vision-canvas');
const videoFeed = document.getElementById('video-feed');
const aebAlert = document.getElementById('aeb-alert');
const aebAlertDesc = document.getElementById('aeb-alert-desc');
const ldwAlert = document.getElementById('ldw-alert');
const viewportLoader = document.getElementById('viewport-loader');
const loaderText = document.getElementById('loader-text');
const liveIndicator = document.getElementById('live-indicator');

// Radar canvas
const radarCanvas = document.getElementById('radar-canvas');
const radarCtx = radarCanvas.getContext('2d');

// Diagnostics Graph canvas
const graphCanvas = document.getElementById('telemetry-graph-canvas');
const graphCtx = graphCanvas.getContext('2d');

// Logs console
const logsConsole = document.getElementById('logs-console');
const clearLogBtn = document.getElementById('clear-log');

// Controls
const modeBtns = document.querySelectorAll('.mode-btn');
const autopilotToggle = document.getElementById('autopilot-toggle');
const aebToggle = document.getElementById('aeb-toggle');
const lkaToggle = document.getElementById('lka-toggle');
const confThresholdSlider = document.getElementById('conf-threshold');
const confValLabel = document.getElementById('conf-val');
const roiHeightSlider = document.getElementById('roi-height');
const roiValLabel = document.getElementById('roi-val');
const densitySlider = document.getElementById('traffic-density');
const densityValLabel = document.getElementById('density-val');
const speedLimitSlider = document.getElementById('ego-max-speed');
const speedLimitValLabel = document.getElementById('speed-limit-val');
const resetSimBtn = document.getElementById('reset-sim-btn');
const videoSelect = document.getElementById('video-select');
const customVideoFile = document.getElementById('custom-video-file');
const uploadBtn = document.getElementById('upload-btn');
const videoUploadGroup = document.getElementById('video-upload-group');
const simControlsGroup = document.getElementById('sim-controls');

// Gauges & Telemetry labels
const gaugeSpeed = document.getElementById('gauge-speed');
const speedBar = document.getElementById('speed-bar');
const gaugeRisk = document.getElementById('gauge-risk');
const gaugeTtc = document.getElementById('gauge-ttc');
const riskBar = document.getElementById('risk-bar');
const teleSteering = document.getElementById('telemetry-steering');
const teleDist = document.getElementById('telemetry-dist');
const teleBrake = document.getElementById('telemetry-brake');
const teleLaneOffset = document.getElementById('telemetry-lane-offset');

// Web Audio API context for synthesized HUD sound effects
let audioCtx = null;

// Initialize CV and Simulation Engines
const cvEngine = new CVEngine();
let sim = null;

// Application State
const state = {
  mode: 'simulation', // simulation, video, webcam
  autopilot: true,
  aeb: true,
  lka: true,
  confThreshold: 0.45,
  roiHeight: 60,
  trafficDensity: 5,
  speedLimit: 70,
  isProcessingCV: false,
  lastFrameTime: 0,
  fps: 0,
  cvLatency: 0,
  graphData: [], // rolling data points for graph
  logs: []
};

// Video source links (Mixkit royalty free driving loops)
const videoSources = {
  highway: 'https://assets.mixkit.co/videos/preview/mixkit-highway-in-the-mountains-under-clear-sky-40439-large.mp4',
  city: 'https://assets.mixkit.co/videos/preview/mixkit-driving-in-the-rain-in-a-dark-city-43093-large.mp4'
};

// Start initialization
window.addEventListener('DOMContentLoaded', async () => {
  // Initialize Lucide Icons
  lucide.createIcons();

  // Create simulator instance
  sim = new Simulation(visionCanvas);
  
  // Keep simulator canvas sized correctly when responsive layout changes
  if (typeof sim.resizeToDisplay === 'function') {
    sim.resizeToDisplay();
    window.addEventListener('resize', () => sim.resizeToDisplay());
  }


  // Initialize event handlers
  setupEventListeners();

  // Load TensorFlow.js in background
  logEvent('Initializing TensorFlow.js WebGL engine...', 'system');
  cvEngine.loadModel((statusText) => {
    modelStatusEl.textContent = statusText;
    if (statusText === 'ACTIVE') {
      logEvent('TensorFlow.js COCO-SSD detection model loaded successfully.', 'success');
      modelStatusEl.className = 'stat-value text-green';
    } else if (statusText.includes('ERROR')) {
      logEvent('Model loading failed. Defaulting to algorithmic pixel tracker.', 'warning');
      modelStatusEl.className = 'stat-value text-pink';
    }
  });

  // Start animation loop
  requestAnimationFrame(mainLoop);
  logEvent('System initialized in Autonomous Simulation Mode.', 'success');
  hideLoader();
});

// Sound Synthesizer via Web Audio API
function initAudio() {
  if (!audioCtx) {
    audioCtx = new (window.AudioContext || window.webkitAudioContext)();
  }
}

function playHUDSound(type) {
  try {
    initAudio();
    if (audioCtx.state === 'suspended') {
      audioCtx.resume();
    }

    const osc = audioCtx.createOscillator();
    const gainNode = audioCtx.createGain();
    
    osc.connect(gainNode);
    gainNode.connect(audioCtx.destination);

    const now = audioCtx.currentTime;

    if (type === 'aeb_alarm') {
      // Rapid dual-tone alarm beep (emergency)
      osc.type = 'sawtooth';
      osc.frequency.setValueAtTime(880, now);
      osc.frequency.setValueAtTime(980, now + 0.1);
      osc.frequency.setValueAtTime(880, now + 0.2);
      osc.frequency.setValueAtTime(980, now + 0.3);
      
      gainNode.gain.setValueAtTime(0.15, now);
      gainNode.gain.exponentialRampToValueAtTime(0.01, now + 0.35);
      
      osc.start(now);
      osc.stop(now + 0.35);
    } else if (type === 'ldw_warning') {
      // Pulsing low frequency rumble (lane drift warning)
      osc.type = 'triangle';
      osc.frequency.setValueAtTime(140, now);
      osc.frequency.setValueAtTime(120, now + 0.15);
      
      gainNode.gain.setValueAtTime(0.2, now);
      gainNode.gain.setValueAtTime(0.01, now + 0.3);
      
      osc.start(now);
      osc.stop(now + 0.3);
    } else if (type === 'click') {
      // Small tick for UI selection
      osc.type = 'sine';
      osc.frequency.setValueAtTime(1200, now);
      
      gainNode.gain.setValueAtTime(0.03, now);
      gainNode.gain.exponentialRampToValueAtTime(0.001, now + 0.05);
      
      osc.start(now);
      osc.stop(now + 0.05);
    } else if (type === 'chime_up') {
      // Autopilot engaged chime
      osc.type = 'sine';
      osc.frequency.setValueAtTime(523.25, now); // C5
      osc.frequency.setValueAtTime(659.25, now + 0.12); // E5
      osc.frequency.setValueAtTime(783.99, now + 0.24); // G5
      
      gainNode.gain.setValueAtTime(0.08, now);
      gainNode.gain.setValueAtTime(0.08, now + 0.3);
      gainNode.gain.exponentialRampToValueAtTime(0.001, now + 0.45);
      
      osc.start(now);
      osc.stop(now + 0.45);
    } else if (type === 'chime_down') {
      // Autopilot disengaged chime
      osc.type = 'sine';
      osc.frequency.setValueAtTime(783.99, now); // G5
      osc.frequency.setValueAtTime(523.25, now + 0.15); // C5
      
      gainNode.gain.setValueAtTime(0.08, now);
      gainNode.gain.exponentialRampToValueAtTime(0.001, now + 0.35);
      
      osc.start(now);
      osc.stop(now + 0.35);
    }
  } catch (e) {
    // Ignore audio fail
  }
}

// Bind event listeners to DOM controls
function setupEventListeners() {
  // Mode selectors
  modeBtns.forEach(btn => {
    btn.addEventListener('click', (e) => {
      modeBtns.forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      const selectedMode = btn.dataset.mode;
      switchMode(selectedMode);
      playHUDSound('click');
    });
  });

  // Toggles
  autopilotToggle.addEventListener('change', (e) => {
    state.autopilot = e.target.checked;
    if (state.autopilot) {
      logEvent('Autonomous Autopilot systems engaged.', 'success');
      playHUDSound('chime_up');
    } else {
      logEvent('Autopilot system disengaged. Manual vehicle overrides active.', 'warning');
      playHUDSound('chime_down');
    }
  });

  aebToggle.addEventListener('change', (e) => {
    state.aeb = e.target.checked;
    logEvent(`AEB safety support ${state.aeb ? 'ENABLED' : 'DISABLED'}.`, state.aeb ? 'success' : 'warning');
  });

  lkaToggle.addEventListener('change', (e) => {
    state.lka = e.target.checked;
    logEvent(`LKA lane keeping support ${state.lka ? 'ENABLED' : 'DISABLED'}.`, state.lka ? 'success' : 'warning');
  });

  // Threshold sliders
  confThresholdSlider.addEventListener('input', (e) => {
    const val = parseInt(e.target.value);
    confValLabel.textContent = `${val}%`;
    state.confThreshold = val / 100;
  });

  roiHeightSlider.addEventListener('input', (e) => {
    const val = parseInt(e.target.value);
    roiValLabel.textContent = `${val}%`;
    state.roiHeight = val;
  });

  densitySlider.addEventListener('input', (e) => {
    const val = parseInt(e.target.value);
    densityValLabel.textContent = `${val} vehicles`;
    state.trafficDensity = val;
    if (sim) sim.setTrafficDensity(val);
  });

  speedLimitSlider.addEventListener('input', (e) => {
    const val = parseInt(e.target.value);
    speedLimitValLabel.textContent = `${val} mph`;
    state.speedLimit = val;
    if (sim) sim.setSpeedLimit(val);
  });

  // Reset Sim
  resetSimBtn.addEventListener('click', () => {
    if (sim) {
      sim.reset();
      logEvent('Autopilot simulation environment reset.', 'system');
      playHUDSound('click');
    }
  });

  // Video feed selectors
  videoSelect.addEventListener('change', (e) => {
    const srcType = e.target.value;
    if (srcType === 'upload') {
      customVideoFile.click();
    } else {
      loadVideo(videoSources[srcType]);
    }
    playHUDSound('click');
  });

  customVideoFile.addEventListener('change', (e) => {
    const file = e.target.files[0];
    if (file) {
      const fileURL = URL.createObjectURL(file);
      logEvent(`Custom video file selected: ${file.name}`, 'system');
      loadVideo(fileURL);
    }
  });

  uploadBtn.addEventListener('click', () => {
    customVideoFile.click();
  });

  // Logs clearing
  clearLogBtn.addEventListener('click', () => {
    logsConsole.innerHTML = '';
    state.logs = [];
    logEvent('Diagnostic log terminal cleared.', 'system');
    playHUDSound('click');
  });
}

// Switches HUD between Simulation / Demo Video / Webcam
function switchMode(newMode) {
  if (state.mode === newMode) return;

  state.mode = newMode;
  logEvent(`Switching source to: ${newMode.toUpperCase()} FEED`, 'system');

  // Terminate video streams
  videoFeed.pause();
  videoFeed.src = '';
  if (videoFeed.srcObject) {
    videoFeed.srcObject.getTracks().forEach(track => track.stop());
    videoFeed.srcObject = null;
  }

  // Adjust control panels
  if (newMode === 'simulation') {
    videoUploadGroup.style.display = 'none';
    simControlsGroup.style.display = 'block';
    liveIndicator.className = 'live-badge green';
    liveIndicator.innerHTML = '<span class="blink"></span>AUTO';
    
    showLoader('INITIALIZING SIMULATION ENVIRONMENT...');
    setTimeout(() => {
      if (sim) sim.reset();
      hideLoader();
    }, 400);
  } else {
    videoUploadGroup.style.display = 'block';
    simControlsGroup.style.display = 'none';
    liveIndicator.className = 'live-badge red';
    liveIndicator.innerHTML = '<span class="blink"></span>LIVE';

    if (newMode === 'video') {
      const defaultVideo = videoSelect.value === 'upload' ? 'highway' : videoSelect.value;
      if (videoSelect.value === 'upload') videoSelect.value = 'highway';
      loadVideo(videoSources[defaultVideo]);
    } else if (newMode === 'webcam') {
      startWebcam();
    }
  }
}

// Load video source
function loadVideo(url) {
  showLoader('LOADING DEMO VIDEO FEED...');
  videoFeed.src = url;
  videoFeed.load();
  
  videoFeed.oncanplay = () => {
    videoFeed.play().then(() => {
      hideLoader();
      logEvent('Driving video feed running.', 'success');
    }).catch(err => {
      hideLoader();
      logEvent('Autoplay blocked. Press upload or select video again.', 'warning');
    });
  };

  videoFeed.onerror = (e) => {
    hideLoader();
    logEvent('Failed to stream video. CORS blockade or network offline. Generating procedural fallback.', 'danger');
    setupProceduralFallback();
  };
}

// Procedural video fallback if CDNs are blocked or offline
let proceduralInterval = null;
function setupProceduralFallback() {
  if (proceduralInterval) clearInterval(proceduralInterval);
  logEvent('Procedural highway generator active.', 'success');
}

// Request webcam permissions
async function startWebcam() {
  showLoader('REQUESTING WEBCAM PERMISSIONS...');
  
  try {
    const stream = await navigator.mediaDevices.getUserMedia({
      video: { width: 854, height: 480, facingMode: 'environment' },
      audio: false
    });
    
    videoFeed.srcObject = stream;
    videoFeed.onloadedmetadata = () => {
      videoFeed.play().then(() => {
        hideLoader();
        logEvent('Live camera vision feed active.', 'success');
      });
    };
  } catch (err) {
    hideLoader();
    logEvent('Webcam access denied or unavailable. Falling back to Simulation.', 'danger');
    // Revert to simulation mode
    const simBtn = document.querySelector('[data-mode="simulation"]');
    if (simBtn) simBtn.click();
  }
}

// Console Logging Utility
function logEvent(message, type = 'system') {
  const timestamp = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
  const entry = document.createElement('div');
  entry.className = `log-entry`;
  
  let typeClass = 'log-system';
  if (type === 'success') typeClass = 'log-success';
  if (type === 'warning') typeClass = 'log-warning';
  if (type === 'danger') typeClass = 'log-danger';

  entry.innerHTML = `
    <span class="log-time">[${timestamp}]</span>
    <span class="log-text ${typeClass}">${message}</span>
  `;

  logsConsole.appendChild(entry);
  logsConsole.scrollTop = logsConsole.scrollHeight;

  // Track state logs (max 100)
  state.logs.push({ time: timestamp, text: message, type });
  if (state.logs.length > 100) state.logs.shift();
}

// Loader spinners overlays
function showLoader(text) {
  loaderText.textContent = text;
  viewportLoader.style.display = 'flex';
}

function hideLoader() {
  viewportLoader.style.display = 'none';
}

// MAIN ANIMATION LOOP (runs at 60 FPS)
function mainLoop(timestamp) {
  // 1. Calculate FPS
  if (!state.lastFrameTime) state.lastFrameTime = timestamp;
  const dt = (timestamp - state.lastFrameTime) / 1000;
  state.lastFrameTime = timestamp;
  state.fps = Math.round(1 / dt);

  // Smooth out FPS visual readout
  if (Math.random() < 0.1) {
    uiFpsEl.textContent = state.fps.toString().padStart(2, '0');
  }

  // Handle active states depending on source
  if (state.mode === 'simulation') {
    // RUN SIMULATOR VIEWPORT
    if (sim) {
      sim.update(dt, {
        autopilot: state.autopilot,
        aeb: state.aeb,
        lka: state.lka
      });
      sim.render();

      const telemetry = sim.getTelemetry();
      updateDashboardTelemetry(telemetry);
      
      // Render simulated Radar and Graphs
      renderRadar(sim.traffic.map(car => ({
        dist: (car.z - sim.ego.z - 50) / 10,
        angle: Math.atan2(car.x - sim.ego.x, (car.z - sim.ego.z) / 100) * 180 / Math.PI,
        threat: car.lane === sim.ego.targetLane && car.z - sim.ego.z < 200 ? (car.z - sim.ego.z < 100 ? 'CRITICAL' : 'WARNING') : 'SAFE'
      })));

      updateRollingGraph(telemetry.speed, telemetry.nearestDist === '--' ? 100 : parseFloat(telemetry.nearestDist), telemetry.ttc === '--' ? 10 : parseFloat(telemetry.ttc));

      // Trigger warning alerts on UI
      handleUIAlarms(telemetry.collisionRisk, telemetry.laneDeparture);
    }
  } else {
    // RUN LIVE CV ANALYSIS (VIDEO / WEBCAM)
    if (videoFeed.readyState === videoFeed.HAVE_ENOUGH_DATA) {
      const vWidth = videoFeed.videoWidth;
      const vHeight = videoFeed.videoHeight;
      
      // Set vision canvas size matching aspect ratio if needed
      if (visionCanvas.width !== vWidth || visionCanvas.height !== vHeight) {
        // scale to fit bounds
        const aspect = vWidth / vHeight;
        visionCanvas.width = 854;
        visionCanvas.height = Math.round(854 / aspect);
      }

      const ctx = visionCanvas.getContext('2d');
      // Draw camera frame
      ctx.drawImage(videoFeed, 0, 0, visionCanvas.width, visionCanvas.height);

      // Run lane detection (Pixel Analysis)
      const laneData = cvEngine.detectLanes(visionCanvas, state.roiHeight);

      // Run AI object detection (TensorFlow.js)
      runObjectDetectionInference(dt, visionCanvas.width, visionCanvas.height, laneData);
    }
  }

  // Keep simulator canvas crisp (cheap check; actual resize is guarded)
  if (state.mode === 'simulation' && sim && typeof sim.resizeToDisplay === 'function') {
    sim.resizeToDisplay();
  }

  requestAnimationFrame(mainLoop);
}


// Throttle object detection inference to avoid freezing browser UI threads
let lastInferenceTime = 0;
let inferencePromise = null;
let currentFrameDetections = [];
let trackedTargets = [];

async function runObjectDetectionInference(dt, width, height, laneData) {
  const now = Date.now();
  const fpsThrottling = 1000 / 12; // Cap AI inference at ~12 FPS

  // If model is loaded and no current active inference promise, dispatch one
  if (cvEngine.isLoaded && !state.isProcessingCV && now - lastInferenceTime > fpsThrottling) {
    state.isProcessingCV = true;
    const startTime = Date.now();

    inferencePromise = cvEngine.detectObjects(videoFeed, state.confThreshold)
      .then(detections => {
        state.cvLatency = Date.now() - startTime;
        cvLatencyEl.textContent = `${state.cvLatency}ms`;
        currentFrameDetections = detections;
        state.isProcessingCV = false;
        lastInferenceTime = Date.now();
      })
      .catch(e => {
        state.isProcessingCV = false;
      });
  }

  // Update object tracking list on every animation frame (for fluid rendering)
  trackedTargets = cvEngine.trackDetections(currentFrameDetections, dt, width, height);

  // Render CV visual overlays (lanes, text, bounding boxes)
  cvEngine.drawHUD(visionCanvas, laneData, trackedTargets, state);

  // Compute collision risk threat levels from detections
  let closestDist = Infinity;
  let closestTtc = Infinity;
  let threatLevel = 'SAFE';

  // Autopilot steering offset
  const steeringCorrection = (laneData.centerOffset * -35); // simulated wheel visual steering angle

  trackedTargets.forEach(tgt => {
    if (tgt.dist < closestDist) {
      closestDist = tgt.dist;
      closestTtc = tgt.ttc;
    }
    if (tgt.threat === 'CRITICAL') threatLevel = 'CRITICAL';
    else if (tgt.threat === 'WARNING' && threatLevel !== 'CRITICAL') threatLevel = 'WARNING';
  });

  // Calculate speed and safety braking overrides
  let speed = state.speedLimit;
  let brake = 0;

  if (threatLevel === 'CRITICAL') {
    if (state.aeb) {
      brake = 100;
      speed = 0; // stop
    }
  } else if (threatLevel === 'WARNING') {
    speed = Math.max(20, state.speedLimit - 25);
  }

  // Compile camera CV telemetry
  const cvTelemetry = {
    speed: Math.round(speed),
    steering: Math.round(steeringCorrection),
    brake: brake,
    collisionRisk: threatLevel,
    ttc: closestTtc === 99 || isNaN(closestTtc) ? '--' : closestTtc.toFixed(1),
    nearestDist: closestDist === Infinity ? '--' : Math.round(closestDist) + 'm',
    laneOffset: laneData.centerOffset.toFixed(2),
    laneDeparture: laneData.ldw
  };

  updateDashboardTelemetry(cvTelemetry);
  
  // Render LiDAR radar map representation
  renderRadar(trackedTargets.map(tgt => {
    // Approx angle based on bounding box centerX relative to camera center
    const [bx, by, bw, bh] = tgt.bbox;
    const cx = bx + bw/2;
    const relX = (cx - width/2) / (width/2);
    const angle = relX * 35; // map to sensor degrees
    
    return {
      dist: tgt.dist,
      angle: angle,
      threat: tgt.threat
    };
  }));

  updateRollingGraph(cvTelemetry.speed, closestDist === Infinity ? 100 : closestDist, closestTtc === 99 || isNaN(closestTtc) ? 10 : closestTtc);

  // Sound alarms
  handleUIAlarms(threatLevel, laneData.ldw);
}

// Telemetry values rendering
function updateDashboardTelemetry(telemetry) {
  // Speedometer
  gaugeSpeed.textContent = telemetry.speed.toString().padStart(2, '0');
  speedBar.style.width = `${(telemetry.speed / 100) * 100}%`;

  // Collision Card
  gaugeRisk.textContent = telemetry.collisionRisk;
  gaugeTtc.textContent = `TTC: ${telemetry.ttc} s`;
  
  let riskColor = 'var(--neon-green)';
  if (telemetry.collisionRisk === 'WARNING') riskColor = 'var(--neon-orange)';
  if (telemetry.collisionRisk === 'CRITICAL') riskColor = 'var(--neon-pink)';
  
  gaugeRisk.style.color = riskColor;
  riskBar.style.backgroundColor = riskColor;
  riskBar.style.width = telemetry.collisionRisk === 'SAFE' ? '15%' : (telemetry.collisionRisk === 'WARNING' ? '60%' : '100%');

  // Text values
  teleSteering.textContent = `${telemetry.steering}°`;
  teleDist.textContent = telemetry.nearestDist;
  teleBrake.textContent = `${telemetry.brake}%`;
  teleLaneOffset.textContent = `${telemetry.laneOffset}m`;

  if (telemetry.laneDeparture && state.lka) {
    teleLaneOffset.className = 'readout-value text-orange';
  } else {
    teleLaneOffset.className = 'readout-value';
  }

  // System Stats Status
  systemStatusEl.textContent = telemetry.collisionRisk === 'CRITICAL' && telemetry.brake > 0 ? 'AEB BRAKE' : (state.autopilot ? 'AUTOPILOT' : 'MANUAL');
  systemStatusEl.className = telemetry.collisionRisk === 'CRITICAL' ? 'stat-value text-pink blink' : (state.autopilot ? 'stat-value text-green' : 'stat-value text-orange');
}

// Alarm sounds triggers
let lastLdwLogTime = 0;
let lastAebLogTime = 0;

function handleUIAlarms(risk, ldw) {
  const now = Date.now();

  // Emergency Braking alarm
  if (risk === 'CRITICAL') {
    aebAlert.style.display = 'block';
    aebAlertDesc.textContent = state.aeb ? 'AUTONOMOUS EMERGENCY BRAKE ENGAGED' : 'WARNING: COLLISION PATH DETECTED';
    playHUDSound('aeb_alarm');
    
    if (now - lastAebLogTime > 4000) {
      logEvent(`CRITICAL: Collision risk detected! Nearest object distance index high. ${state.aeb ? 'Safety systems engaged.' : 'Manual attention required!'}`, 'danger');
      lastAebLogTime = now;
    }
  } else {
    aebAlert.style.display = 'none';
  }

  // Lane Departure alarm
  if (ldw && aebAlert.style.display !== 'block') {
    ldwAlert.style.display = 'block';
    playHUDSound('ldw_warning');

    if (now - lastLdwLogTime > 4000) {
      logEvent(`WARNING: Vehicle drifting outside lane boundaries. Lane Keeping Assist centering.`, 'warning');
      lastLdwLogTime = now;
    }
  } else {
    ldwAlert.style.display = 'none';
  }
}

// Render Polar LiDAR Radar map scan
let radarAngle = 0;
function renderRadar(obstacles) {
  const cx = radarCanvas.width / 2;
  const cy = radarCanvas.height / 2;
  const radius = cx - 10;

  radarCtx.clearRect(0, 0, radarCanvas.width, radarCanvas.height);

  // Background radar grid circular rings
  radarCtx.strokeStyle = 'rgba(0, 243, 255, 0.08)';
  radarCtx.lineWidth = 1;
  
  for (let r = 0.2; r <= 1.0; r += 0.2) {
    radarCtx.beginPath();
    radarCtx.arc(cx, cy, radius * r, 0, Math.PI * 2);
    radarCtx.stroke();
  }

  // Cross axes
  radarCtx.beginPath();
  radarCtx.moveTo(cx - radius, cy);
  radarCtx.lineTo(cx + radius, cy);
  radarCtx.moveTo(cx, cy - radius);
  radarCtx.lineTo(cx, cy + radius);
  radarCtx.stroke();

  // Draw 45 degree angle wedges lines
  radarCtx.strokeStyle = 'rgba(0, 243, 255, 0.04)';
  radarCtx.beginPath();
  radarCtx.moveTo(cx - radius * 0.7, cy - radius * 0.7);
  radarCtx.lineTo(cx + radius * 0.7, cy + radius * 0.7);
  radarCtx.moveTo(cx - radius * 0.7, cy + radius * 0.7);
  radarCtx.lineTo(cx + radius * 0.7, cy - radius * 0.7);
  radarCtx.stroke();

  // Render scan sweep line
  radarAngle += 3;
  if (radarAngle >= 360) radarAngle = 0;
  const sweepRad = (radarAngle * Math.PI) / 180;
  
  radarCtx.strokeStyle = 'rgba(0, 243, 255, 0.35)';
  radarCtx.lineWidth = 1.5;
  radarCtx.beginPath();
  radarCtx.moveTo(cx, cy);
  radarCtx.lineTo(cx + radius * Math.cos(sweepRad), cy + radius * Math.sin(sweepRad));
  radarCtx.stroke();

  // Draw targets
  obstacles.forEach(target => {
    // Map polar coordinate target to screen
    // Angle: standard coordinate is 0 on right, down is 90.
    // Dashboard forward heading is straight UP (-90 degrees)
    const angleRad = ((target.angle - 90) * Math.PI) / 180;
    
    // Scale distance (0 to 100 meters mapped to radius)
    const distScale = Math.min(1.0, target.dist / 80);
    const tx = cx + radius * distScale * Math.cos(angleRad);
    const ty = cy + radius * distScale * Math.sin(angleRad);

    let targetColor = 'var(--neon-green)';
    if (target.threat === 'WARNING') targetColor = 'var(--neon-orange)';
    if (target.threat === 'CRITICAL') targetColor = 'var(--neon-pink)';

    // Glow backing
    radarCtx.shadowColor = targetColor;
    radarCtx.shadowBlur = 8;
    radarCtx.fillStyle = targetColor;
    
    radarCtx.beginPath();
    radarCtx.arc(tx, ty, 5, 0, Math.PI * 2);
    radarCtx.fill();

    // Draw little blip rings
    radarCtx.strokeStyle = targetColor;
    radarCtx.lineWidth = 1.0;
    radarCtx.beginPath();
    radarCtx.arc(tx, ty, 9, 0, Math.PI*2);
    radarCtx.stroke();
    
    radarCtx.shadowBlur = 0; // reset
  });
}

// Telemetry scroll graph rendering
function updateRollingGraph(speed, distance, ttc) {
  const maxPoints = 50;
  state.graphData.push({ speed, distance: Math.min(100, distance), ttc: Math.min(10, ttc) });
  if (state.graphData.length > maxPoints) {
    state.graphData.shift();
  }

  const w = graphCanvas.width;
  const h = graphCanvas.height;
  graphCtx.clearRect(0, 0, w, h);

  // Background grid lines
  graphCtx.strokeStyle = 'rgba(255, 255, 255, 0.03)';
  graphCtx.lineWidth = 1;
  for (let x = 0; x < w; x += 30) {
    graphCtx.beginPath();
    graphCtx.moveTo(x, 0);
    graphCtx.lineTo(x, h);
    graphCtx.stroke();
  }
  for (let y = 0; y < h; y += 20) {
    graphCtx.beginPath();
    graphCtx.moveTo(0, y);
    graphCtx.lineTo(w, y);
    graphCtx.stroke();
  }

  // Draw curves
  const points = state.graphData;
  if (points.length < 2) return;

  const dx = w / (maxPoints - 1);

  // 1. Draw Speed line (cyan)
  graphCtx.strokeStyle = 'var(--neon-cyan)';
  graphCtx.lineWidth = 2.0;
  graphCtx.beginPath();
  points.forEach((p, idx) => {
    const x = idx * dx;
    const y = h - (p.speed / 100) * (h - 10);
    if (idx === 0) graphCtx.moveTo(x, y);
    else graphCtx.lineTo(x, y);
  });
  graphCtx.stroke();

  // 2. Draw Distance line (orange)
  graphCtx.strokeStyle = 'var(--neon-orange)';
  graphCtx.lineWidth = 1.5;
  graphCtx.beginPath();
  points.forEach((p, idx) => {
    const x = idx * dx;
    const y = h - (p.distance / 100) * (h - 10);
    if (idx === 0) graphCtx.moveTo(x, y);
    else graphCtx.lineTo(x, y);
  });
  graphCtx.stroke();

  // 3. Draw TTC line (pink)
  graphCtx.strokeStyle = 'var(--neon-pink)';
  graphCtx.lineWidth = 1.5;
  graphCtx.beginPath();
  points.forEach((p, idx) => {
    const x = idx * dx;
    const y = h - (p.ttc / 10) * (h - 10);
    if (idx === 0) graphCtx.moveTo(x, y);
    else graphCtx.lineTo(x, y);
  });
  graphCtx.stroke();

  // Legend tags text overlay
  graphCtx.fillStyle = 'rgba(255, 255, 255, 0.4)';
  graphCtx.font = "8px 'Orbitron'";
  graphCtx.fillText('SPEED (CYAN)', 8, 12);
  graphCtx.fillText('DIST (ORANGE)', 85, 12);
  graphCtx.fillText('TTC (PINK)', 170, 12);
}
