/**
 * Nexus Autonomous CV Engine
 * Handles real-time pixel-based lane detection, depth mapping,
 * object tracking, and tf.js COCO-SSD AI model inference.
 */

class CVEngine {
  constructor() {
    this.model = null;
    this.isLoading = false;
    this.isLoaded = false;
    this.detections = [];
    this.trackedObjects = new Map(); // object tracking registry
    this.nextTrackId = 1;
  }

  async loadModel(onProgressCallback) {
    if (this.isLoaded) return;
    this.isLoading = true;
    if (onProgressCallback) onProgressCallback('LOADING COCO-SSD MODEL...');

    try {
      // Initialize TensorFlow.js
      await tf.ready();
      // Load COCO-SSD object detector
      this.model = await cocoSsd.load({
        base: 'lite_mobilenet_v2' // use lightweight model for fast browser execution
      });
      this.isLoaded = true;
      this.isLoading = false;
      if (onProgressCallback) onProgressCallback('ACTIVE');
    } catch (err) {
      console.error('Failed to load TensorFlow.js model:', err);
      if (onProgressCallback) onProgressCallback('LOAD ERROR (USING SIMULATOR)');
    }
  }

  // Runs object detection on a frame (video or canvas) asynchronously
  async detectObjects(videoElement, confidenceThreshold) {
    if (!this.isLoaded || !this.model) return [];

    try {
      const rawDetections = await this.model.detect(videoElement);
      
      // Filter for driving-related objects
      const drivingClasses = ['car', 'truck', 'bus', 'motorcycle', 'person', 'bicycle', 'stop sign', 'traffic light'];
      return rawDetections.filter(d => 
        drivingClasses.includes(d.class) && 
        d.score >= confidenceThreshold
      );
    } catch (e) {
      console.warn('Inference error:', e);
      return [];
    }
  }

  // Computes pixel-based lane markers from canvas image data
  detectLanes(srcCanvas, roiHeightPercent) {
    const ctx = srcCanvas.getContext('2d');
    const width = srcCanvas.width;
    const height = srcCanvas.height;

    // Region of Interest (ROI) boundaries
    const roiTop = height * (roiHeightPercent / 100);
    const roiBottom = height * 0.95;
    const roiHeight = roiBottom - roiTop;

    // Scan parameters
    const scanLinesCount = 6;
    const leftLanePoints = [];
    const rightLanePoints = [];

    // Extract image data for performance
    let imgData;
    try {
      imgData = ctx.getImageData(0, roiTop, width, roiHeight);
    } catch (e) {
      // Cross-origin issues for custom videos
      return { leftPoints: [], rightPoints: [], centerOffset: 0, ldw: false };
    }

    const data = imgData.data;

    // Scan lines vertically down the ROI
    for (let i = 0; i < scanLinesCount; i++) {
      const relativeY = Math.round((roiHeight / (scanLinesCount - 1)) * i);
      const absY = roiTop + relativeY;

      // Scan horizontally across the center of the lane
      const centerIndex = width / 2;
      const scanWidth = width * 0.9;
      const startX = Math.round(centerIndex - scanWidth / 2);
      const endX = Math.round(centerIndex + scanWidth / 2);

      let bestLeftX = null;
      let maxLeftMetric = 0;
      let bestRightX = null;
      let maxRightMetric = 0;

      // Scan from center outwards for safety
      // Left side search (center to left)
      for (let x = Math.round(centerIndex); x > startX; x--) {
        const idx = (relativeY * width + x) * 4;
        const r = data[idx];
        const g = data[idx + 1];
        const b = data[idx + 2];

        // Highlight white/yellow markings
        // White: high intensity all channels. Yellow: high red & green, low blue.
        const brightness = (r + g + b) / 3;
        const yellowMetric = (r + g) / 2 - b;
        
        let metric = 0;
        if (brightness > 175) metric = brightness; // white
        else if (r > 150 && g > 130 && b < 100) metric = yellowMetric; // yellow

        if (metric > maxLeftMetric && metric > 50) {
          maxLeftMetric = metric;
          bestLeftX = x;
        }
      }

      // Right side search (center to right)
      for (let x = Math.round(centerIndex); x < endX; x++) {
        const idx = (relativeY * width + x) * 4;
        const r = data[idx];
        const g = data[idx + 1];
        const b = data[idx + 2];

        const brightness = (r + g + b) / 3;
        const yellowMetric = (r + g) / 2 - b;
        
        let metric = 0;
        if (brightness > 175) metric = brightness;
        else if (r > 150 && g > 130 && b < 100) metric = yellowMetric;

        if (metric > maxRightMetric && metric > 50) {
          maxRightMetric = metric;
          bestRightX = x;
        }
      }

      // Collect valid markers
      if (bestLeftX !== null) leftLanePoints.push({ x: bestLeftX, y: absY });
      if (bestRightX !== null) rightLanePoints.push({ x: bestRightX, y: absY });
    }

    // Lane Tracking & Offsets
    // Default lanes if detection fails
    const defaultLeft = [];
    const defaultRight = [];
    for (let i = 0; i < scanLinesCount; i++) {
      const absY = roiTop + (roiHeight / (scanLinesCount - 1)) * i;
      const progress = i / (scanLinesCount - 1);
      // Linear perspective convergence coordinates
      const laneSpread = 260 * progress + 80;
      defaultLeft.push({ x: width / 2 - laneSpread, y: absY });
      defaultRight.push({ x: width / 2 + laneSpread, y: absY });
    }

    // Filter noise: need at least 3 points for a stable lane boundary
    const finalLeft = leftLanePoints.length >= 3 ? leftLanePoints : defaultLeft;
    const finalRight = rightLanePoints.length >= 3 ? rightLanePoints : defaultRight;

    // Calculate center offset at the bottom of the screen (closest to ego vehicle)
    const bottomL = finalLeft[finalLeft.length - 1].x;
    const bottomR = finalRight[finalRight.length - 1].x;
    const laneMidpoint = (bottomL + bottomR) / 2;
    const screenCenter = width / 2;
    
    // Pixel deviation to meters (assume standard lane width is 3.7 meters = ~500 pixels spread at bottom)
    const laneWidthPixels = bottomR - bottomL;
    const pixelToMeterScale = 3.7 / (laneWidthPixels || 500);
    const centerOffset = (laneMidpoint - screenCenter) * pixelToMeterScale;

    // Lane Departure Warning (LDW) trigger if offset is high (> 0.8 meters)
    const ldw = Math.abs(centerOffset) > 0.75;

    return {
      leftPoints: finalLeft,
      rightPoints: finalRight,
      centerOffset: centerOffset,
      ldw: ldw
    };
  }

  // Update object tracking, depth heuristics and TTC warning values
  trackDetections(detections, dt, width, height) {
    const currentFrameTargets = [];
    const activeIds = new Set();

    // Focal length factor for camera distance approximation
    // Larger f = closer objects seem further away
    const virtualFocalLength = 360; 

    detections.forEach(det => {
      const [bx, by, bw, bh] = det.bbox;
      const cx = bx + bw / 2;
      const cy = by + bh; // base center of object

      // 1. Estimate depth/distance in meters
      // Average physical heights: car = 1.5m, person = 1.75m, truck = 2.8m, motorcycle = 1.2m
      let realHeight = 1.5;
      if (det.class === 'person') realHeight = 1.75;
      else if (det.class === 'truck' || det.class === 'bus') realHeight = 2.8;
      else if (det.class === 'motorcycle' || det.class === 'bicycle') realHeight = 1.25;

      // Distance D = (realHeight * focalLength) / boxHeightInPixels
      const dist = (realHeight * virtualFocalLength) / bh;

      // 2. Multi-object tracking (IoU overlap mapping)
      let matchedId = null;
      let minDistance = 60; // pixel distance threshold to associate tracking

      for (let [trackId, obj] of this.trackedObjects) {
        // Compute Euclidean distance of box centers
        const dx = cx - obj.cx;
        const dy = cy - obj.cy;
        const distPixels = Math.sqrt(dx * dx + dy * dy);

        if (distPixels < minDistance) {
          minDistance = distPixels;
          matchedId = trackId;
        }
      }

      let speed = 0;
      let ttc = 99;

      if (matchedId) {
        const obj = this.trackedObjects.get(matchedId);
        
        // Calculate relative speed (delta distance over delta time)
        // Convert to miles per hour
        const deltaDist = obj.dist - dist; // positive means object is approaching
        const relSpeedMS = deltaDist / (dt || 0.05); // m/s
        
        // Apply running average smooth filter
        const smoothAlpha = 0.3;
        const lastSpeed = obj.speed || 0;
        speed = lastSpeed + smoothAlpha * (relSpeedMS * 2.23694 - lastSpeed); // convert m/s to mph

        // Calculate Time-to-Collision (TTC)
        if (deltaDist > 0.05 && speed > 1) { // moving closer
          const speedMS = (speed * 1.60934 * 1000) / 3600;
          ttc = dist / speedMS;
        }

        // Update tracking history
        this.trackedObjects.set(matchedId, {
          class: det.class,
          cx: cx,
          cy: cy,
          bbox: det.bbox,
          dist: dist,
          speed: speed,
          ttc: ttc,
          lastSeen: Date.now()
        });
      } else {
        // Register new tracking target
        matchedId = this.nextTrackId++;
        this.trackedObjects.set(matchedId, {
          class: det.class,
          cx: cx,
          cy: cy,
          bbox: det.bbox,
          dist: dist,
          speed: 0,
          ttc: 99,
          lastSeen: Date.now()
        });
      }

      activeIds.add(matchedId);

      // 3. Assess lateral collision path (ego-lane collision corridor)
      // Standard camera FOV ego path is within the center width columns
      const laneBoundaryLeft = width * 0.35;
      const laneBoundaryRight = width * 0.65;
      const isInCollisionPath = cx >= laneBoundaryLeft && cx <= laneBoundaryRight;

      // Threat severity assessment
      let threat = 'SAFE';
      if (isInCollisionPath) {
        if (dist < 10 || (ttc < 2.0 && ttc > 0)) {
          threat = 'CRITICAL';
        } else if (dist < 25 || (ttc < 4.0 && ttc > 0)) {
          threat = 'WARNING';
        }
      }

      currentFrameTargets.push({
        id: matchedId,
        class: det.class,
        bbox: det.bbox,
        dist: dist,
        speed: speed,
        ttc: ttc,
        threat: threat,
        score: det.score
      });
    });

    // Clean up stale objects (not seen in last 1.5 seconds)
    const now = Date.now();
    for (let [trackId, obj] of this.trackedObjects) {
      if (!activeIds.has(trackId) && now - obj.lastSeen > 1500) {
        this.trackedObjects.delete(trackId);
      }
    }

    return currentFrameTargets;
  }

  // Draw HUD overlays for lane polygons, object targets, and diagnostics
  drawHUD(canvas, laneData, targets, config) {
    const ctx = canvas.getContext('2d');
    const width = canvas.width;
    const height = canvas.height;

    // 1. Draw Lane Polygon overlay
    if (laneData.leftPoints.length > 0 && laneData.rightPoints.length > 0) {
      ctx.beginPath();
      // Start bottom left, go up left boundary
      ctx.moveTo(laneData.leftPoints[laneData.leftPoints.length - 1].x, laneData.leftPoints[laneData.leftPoints.length - 1].y);
      for (let i = laneData.leftPoints.length - 2; i >= 0; i--) {
        ctx.lineTo(laneData.leftPoints[i].x, laneData.leftPoints[i].y);
      }
      // Connect to top right, go down right boundary
      for (let i = 0; i < laneData.rightPoints.length; i++) {
        ctx.lineTo(laneData.rightPoints[i].x, laneData.rightPoints[i].y);
      }
      ctx.closePath();

      // Lane tint: flashing red if lane departure warning active
      const overlayColor = laneData.ldw 
        ? 'rgba(255, 0, 85, 0.25)' 
        : 'rgba(9, 255, 128, 0.15)';
      ctx.fillStyle = overlayColor;
      ctx.fill();

      // Draw boundary stroke lines
      ctx.lineWidth = 3;
      
      // Left Line
      ctx.strokeStyle = laneData.ldw ? 'var(--neon-pink)' : 'rgba(9, 255, 128, 0.8)';
      ctx.beginPath();
      laneData.leftPoints.forEach((p, idx) => {
        if (idx === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.stroke();

      // Right Line
      ctx.strokeStyle = laneData.ldw ? 'var(--neon-pink)' : 'rgba(9, 255, 128, 0.8)';
      ctx.beginPath();
      laneData.rightPoints.forEach((p, idx) => {
        if (idx === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.stroke();

      // Draw scan markers crosshairs (to show raw calculations)
      ctx.fillStyle = 'var(--neon-cyan)';
      laneData.leftPoints.forEach(p => {
        ctx.fillRect(p.x - 2, p.y - 2, 4, 4);
      });
      laneData.rightPoints.forEach(p => {
        ctx.fillRect(p.x - 2, p.y - 2, 4, 4);
      });
    }

    // 2. Draw Target Bounding Boxes and HUD overlays
    targets.forEach(tgt => {
      const [x, y, w, h] = tgt.bbox;
      
      // Select visual styling according to threat levels
      let color = 'var(--neon-green)';
      let shadowColor = 'rgba(9, 255, 128, 0.4)';
      let thickness = 1.5;

      if (tgt.threat === 'CRITICAL') {
        color = 'var(--neon-pink)';
        shadowColor = 'rgba(255, 0, 85, 0.6)';
        thickness = 3.0;
      } else if (tgt.threat === 'WARNING') {
        color = 'var(--neon-orange)';
        shadowColor = 'rgba(255, 157, 0, 0.5)';
        thickness = 2.0;
      }

      // Corner-brackets style bounding boxes
      ctx.strokeStyle = color;
      ctx.lineWidth = thickness;
      
      const cornerSize = Math.max(10, Math.min(w * 0.2, 30));
      
      // Top Left Corner
      ctx.beginPath();
      ctx.moveTo(x + cornerSize, y);
      ctx.lineTo(x, y);
      ctx.lineTo(x, y + cornerSize);
      ctx.stroke();

      // Top Right Corner
      ctx.beginPath();
      ctx.moveTo(x + w - cornerSize, y);
      ctx.lineTo(x + w, y);
      ctx.lineTo(x + w, y + cornerSize);
      ctx.stroke();

      // Bottom Left Corner
      ctx.beginPath();
      ctx.moveTo(x, y + h - cornerSize);
      ctx.lineTo(x, y + h);
      ctx.lineTo(x + cornerSize, y + h);
      ctx.stroke();

      // Bottom Right Corner
      ctx.beginPath();
      ctx.moveTo(x + w, y + h - cornerSize);
      ctx.lineTo(x + w, y + h);
      ctx.lineTo(x + w - cornerSize, y + h);
      ctx.stroke();

      // Draw faint center target reticle
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.1)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(x + w/2, y + h/2, 6, 0, Math.PI*2);
      ctx.stroke();

      // Bounding box HUD Text labels
      ctx.fillStyle = color;
      ctx.font = "bold 10px 'Orbitron'";
      
      const labelText = `${tgt.class.toUpperCase()} ID:${tgt.id}`;
      const statsText = `D: ${tgt.dist.toFixed(1)}m | TTC: ${tgt.ttc === 99 ? '--' : tgt.ttc.toFixed(1)}s`;
      
      ctx.fillText(labelText, x, y - 18);
      ctx.fillText(statsText, x, y - 6);

      // Distance pointer line from center bottom (to resemble sensor tracking)
      ctx.strokeStyle = 'rgba(0, 243, 255, 0.15)';
      ctx.lineWidth = 1.0;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(width / 2, height - 10);
      ctx.lineTo(x + w / 2, y + h);
      ctx.stroke();
      ctx.setLineDash([]); // Reset
    });

    // 3. Draw cockpit camera HUD overlays
    this.drawCockpitHUDOverlay(ctx, width, height, laneData.centerOffset);
  }

  drawCockpitHUDOverlay(ctx, width, height, centerOffset) {
    const cx = width / 2;
    const cy = height * 0.65;

    // Draw horizon reference lines
    ctx.strokeStyle = 'rgba(0, 243, 255, 0.1)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - 150, cy);
    ctx.lineTo(cx - 50, cy);
    ctx.moveTo(cx + 50, cy);
    ctx.lineTo(cx + 150, cy);
    
    // Crosshairs vertical indicators
    ctx.moveTo(cx, cy - 40);
    ctx.lineTo(cx, cy - 20);
    ctx.moveTo(cx, cy + 20);
    ctx.lineTo(cx, cy + 40);
    ctx.stroke();

    // Digital steering yaw box
    ctx.fillStyle = 'rgba(7, 9, 14, 0.7)';
    ctx.strokeStyle = 'rgba(0, 243, 255, 0.3)';
    ctx.lineWidth = 1;
    ctx.fillRect(cx - 60, height - 35, 120, 20);
    ctx.strokeRect(cx - 60, height - 35, 120, 20);

    ctx.fillStyle = 'var(--text-primary)';
    ctx.font = "bold 9px 'Orbitron'";
    ctx.textAlign = 'center';
    
    const steerText = centerOffset > 0 ? `STEER L: ${Math.abs(centerOffset).toFixed(2)}m` : `STEER R: ${Math.abs(centerOffset).toFixed(2)}m`;
    ctx.fillText(Math.abs(centerOffset) < 0.1 ? 'STEER CENTER' : steerText, cx, height - 22);
  }
}
window.CVEngine = CVEngine;
