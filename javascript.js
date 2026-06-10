/**
 * Nexus Autonomous Driving Simulation Engine
 * Implements a pseudo-3D perspective road system (OutRun-style)
 * with raycasting sensors, traffic, and autopilot AI logic.
 */

class Simulation {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.width = canvas.width;
    this.height = canvas.height;

    // Simulation Constants
    this.roadWidth = 1400; // virtual width
    this.laneCount = 3;
    this.segmentLength = 100; // length of each road segment
    this.cameraHeight = 800;
    this.cameraDepth = 0.8; // perspective depth factor
    this.fov = 60;
    this.horizonY = this.height * 0.55; // horizon height on screen

    this.reset();
  }

  reset() {
    // Road Segments
    this.segments = [];
    this.createRoad();

    // Ego Vehicle State
    this.ego = {
      x: 0, // lateral position (-1 to 1 relative to road width)
      z: 0, // distance along road
      speed: 0, // mph
      maxSpeed: 70, // mph
      targetSpeed: 70,
      accel: 0.8,
      decel: 1.5,
      brake: 0, // 0 to 100%
      steering: 0, // steering angle degrees
      targetLane: 1, // 0: Left, 1: Center, 2: Right
      width: 320, // virtual width
      height: 180, // virtual height
      aebActive: false,
      lkaActive: true,
      autopilot: true,
      collisionRisk: 'SAFE',
      ttc: 99
    };

    // Traffic Cars
    this.traffic = [];
    this.maxTraffic = 5;
    this.initTraffic();

    // Raycast Sensors
    this.sensors = [
      { angle: -45, range: 180, distance: 180, hit: null },
      { angle: -20, range: 250, distance: 250, hit: null },
      { angle: 0,   range: 300, distance: 300, hit: null },
      { angle: 20,  range: 250, distance: 250, hit: null },
      { angle: 45,  range: 180, distance: 180, hit: null }
    ];

    // Control parameters
    this.roadLength = this.segments.length * this.segmentLength;
  }

  createRoad() {
    // Create a looping highway with gentle curves
    const totalSegments = 500;
    for (let i = 0; i < totalSegments; i++) {
      let curve = 0;
      if (i > 100 && i < 150) curve = 1.5;   // curve right
      if (i > 200 && i < 260) curve = -2.0;  // curve left
      if (i > 320 && i < 380) curve = 1.0;   // curve right
      
      this.segments.push({
        index: i,
        p1: { x: 0, y: 0, z: i * this.segmentLength },
        p2: { x: 0, y: 0, z: (i + 1) * this.segmentLength },
        curve: curve,
        color: Math.floor(i / 3) % 2 === 0 ? 'dark' : 'light'
      });
    }
  }

  initTraffic() {
    this.traffic = [];
    const laneX = [-0.6, 0, 0.6]; // left, center, right coordinates
    
    for (let i = 0; i < this.maxTraffic; i++) {
      const lane = Math.floor(Math.random() * 3);
      this.traffic.push({
        id: i + 1,
        lane: lane,
        x: laneX[lane] + (Math.random() * 0.1 - 0.05),
        z: 300 + i * 220 + (Math.random() * 80),
        speed: 35 + Math.random() * 20, // constant speed
        width: 320,
        height: 180,
        type: Math.random() > 0.3 ? 'car' : 'truck',
        color: ['#00f3ff', '#ff0055', '#ff9d00', '#ffffff', '#888888'][Math.floor(Math.random() * 5)]
      });
    }
  }

  setTrafficDensity(count) {
    this.maxTraffic = count;
    // Rescale traffic
    if (this.traffic.length < count) {
      const laneX = [-0.6, 0, 0.6];
      while (this.traffic.length < count) {
        const lane = Math.floor(Math.random() * 3);
        const maxZ = this.traffic.reduce((max, c) => Math.max(max, c.z), this.ego.z);
        this.traffic.push({
          id: this.traffic.length + 1,
          lane: lane,
          x: laneX[lane] + (Math.random() * 0.1 - 0.05),
          z: maxZ + 200 + Math.random() * 100,
          speed: 35 + Math.random() * 20,
          width: 320,
          height: 180,
          type: Math.random() > 0.3 ? 'car' : 'truck',
          color: ['#00f3ff', '#ff0055', '#ff9d00', '#ffffff', '#888888'][Math.floor(Math.random() * 5)]
        });
      }
    } else if (this.traffic.length > count) {
      this.traffic = this.traffic.slice(0, count);
    }
  }

  setSpeedLimit(limit) {
    this.ego.maxSpeed = limit;
  }

  // Projects 3D road/car coordinate to 2D canvas space
  project(p, cameraX, cameraY, cameraZ) {
    const relativeX = p.x - cameraX;
    const relativeY = p.y - cameraY;
    const relativeZ = p.z - cameraZ;

    if (relativeZ <= 0) return { x: 0, y: 0, scale: 0 };

    const scale = this.cameraDepth / (relativeZ / this.cameraHeight);
    const screenX = Math.round((this.width / 2) + (scale * relativeX));
    const screenY = Math.round(this.horizonY + (scale * relativeY));
    
    return {
      x: screenX,
      y: screenY,
      scale: scale
    };
  }

  update(dt, settings) {
    this.ego.autopilot = settings.autopilot;
    this.ego.aebActive = settings.aeb;
    this.ego.lkaActive = settings.lka;

    // 1. Update Traffic Cars
    const laneX = [-0.6, 0, 0.6];
    this.traffic.forEach(car => {
      car.z += (car.speed * 1.60934 * 1000 / 3600) * dt; // convert mph to m/s, then apply dt
      
      // If car is way behind, recycle it far ahead
      if (car.z < this.ego.z - 100) {
        car.z = this.ego.z + 800 + Math.random() * 200;
        car.lane = Math.floor(Math.random() * 3);
        car.x = laneX[car.lane] + (Math.random() * 0.1 - 0.05);
        car.speed = 35 + Math.random() * 20;
      }
      
      // Slowly steer traffic back to center of their lane
      const targetX = laneX[car.lane];
      car.x += (targetX - car.x) * 0.05;
    });

    // Sort traffic by depth so we render background cars first
    this.traffic.sort((a, b) => b.z - a.z);

    // 2. Autopilot AI Decision Loop (ACC and LKA)
    this.runAutopilotAI(dt);

    // 3. Update Ego Physics
    // Speed update
    const speedMS = this.ego.speed * 1.60934 * 1000 / 3600; // convert mph to m/s
    this.ego.z += speedMS * dt;

    // Lateral steering physics
    const targetX = laneX[this.ego.targetLane];
    const steerDiff = targetX - this.ego.x;
    
    if (Math.abs(steerDiff) > 0.01) {
      const steerDirection = Math.sign(steerDiff);
      // turn wheel visually
      this.ego.steering = steerDirection * 25 * Math.min(1, Math.abs(steerDiff) * 3);
      // move vehicle laterally
      this.ego.x += steerDirection * 0.6 * dt * Math.min(1, this.ego.speed / 10);
    } else {
      this.ego.steering *= 0.8; // center wheel
      this.ego.x = targetX;
    }

    // Wrap road distance
    if (this.ego.z >= this.roadLength) {
      this.ego.z -= this.roadLength;
      this.traffic.forEach(car => car.z -= this.roadLength);
    }

    // 4. Update Sensors (Raycast LiDAR against traffic)
    this.updateSensors();
  }

  runAutopilotAI(dt) {
    const laneX = [-0.6, 0, 0.6];
    
    // Find nearest vehicle ahead in our lane
    let closestCar = null;
    let closestDist = Infinity;

    this.traffic.forEach(car => {
      if (car.lane === this.ego.targetLane && car.z > this.ego.z) {
        const dist = car.z - this.ego.z;
        if (dist < closestDist) {
          closestDist = dist;
          closestCar = car;
        }
      }
    });

    // Speed Control (Adaptive Cruise Control)
    this.ego.targetSpeed = this.ego.maxSpeed;
    this.ego.brake = 0;
    this.ego.collisionRisk = 'SAFE';
    this.ego.ttc = 99;

    if (closestCar) {
      const distInMeters = (closestDist - 50) / 10; // offset for size, scale to "meters"
      const relativeSpeedMph = this.ego.speed - closestCar.speed;
      
      // Calculate Time-to-Collision (TTC)
      if (relativeSpeedMph > 0) {
        const relSpeedMS = (relativeSpeedMph * 1.60934 * 1000) / 3600;
        this.ego.ttc = distInMeters / relSpeedMS;
      }

      // Safety alerts based on distance and TTC
      if (distInMeters < 8 || (this.ego.ttc < 1.8 && this.ego.ttc > 0)) {
        this.ego.collisionRisk = 'CRITICAL';
        if (this.ego.aebActive) {
          // Engaged Emergency Braking!
          this.ego.brake = 100;
          this.ego.targetSpeed = 0;
        }
      } else if (distInMeters < 22 || (this.ego.ttc < 3.5 && this.ego.ttc > 0)) {
        this.ego.collisionRisk = 'WARNING';
        this.ego.targetSpeed = closestCar.speed - 5; // slow down slightly below them
      } else if (distInMeters < 45) {
        // Comfort deceleration
        this.ego.targetSpeed = closestCar.speed;
      }
    }

    // Autopilot active driver inputs
    if (this.ego.autopilot) {
      // Accelerate / Decelerate towards target speed
      if (this.ego.speed < this.ego.targetSpeed) {
        this.ego.speed += this.ego.accel * 60 * dt;
        if (this.ego.speed > this.ego.targetSpeed) this.ego.speed = this.ego.targetSpeed;
      } else if (this.ego.speed > this.ego.targetSpeed) {
        const decelRate = this.ego.brake > 0 ? this.ego.decel * 4 : this.ego.decel;
        this.ego.speed -= decelRate * 60 * dt;
        if (this.ego.speed < this.ego.targetSpeed) this.ego.speed = this.ego.targetSpeed;
      }

      // Autopilot autonomous lane change decision
      if (closestCar && (closestDist - 50) / 10 < 30 && this.ego.speed < this.ego.maxSpeed - 10) {
        // We are stuck behind a slower car! Try to change lanes.
        this.attemptAutonomousLaneChange();
      }
    } else {
      // Manual Driving: slowly coast if no key input (handled in app.js, simulator defaults to autopilot)
      if (this.ego.speed < this.ego.targetSpeed) {
        this.ego.speed += 0.2;
      } else if (this.ego.speed > this.ego.targetSpeed) {
        this.ego.speed -= 1.0;
      }
    }

    if (this.ego.speed < 0) this.ego.speed = 0;
  }

  attemptAutonomousLaneChange() {
    const currentLane = this.ego.targetLane;
    const checkLanes = [];
    
    // Choose adjacent lanes to check
    if (currentLane === 1) {
      // Center lane can change left or right. Prioritize left (standard overtaking)
      checkLanes.push(0); // Left
      checkLanes.push(2); // Right
    } else if (currentLane === 0) {
      checkLanes.push(1); // Left can only move to center
    } else {
      checkLanes.push(1); // Right can only move to center
    }

    for (let lane of checkLanes) {
      // Check if lane is clear (no cars 80px behind and 200px in front)
      let clear = true;
      this.traffic.forEach(car => {
        if (car.lane === lane) {
          const relativeZ = car.z - this.ego.z;
          if (relativeZ > -100 && relativeZ < 280) {
            clear = false; // Blocked!
          }
        }
      });

      if (clear) {
        // Initiate lane change!
        this.ego.targetLane = lane;
        break;
      }
    }
  }

  updateSensors() {
    const laneX = [-0.6, 0, 0.6];
    
    this.sensors.forEach(sensor => {
      sensor.hit = null;
      sensor.distance = sensor.range;

      // Project sensor vector
      const angleRad = (sensor.angle * Math.PI) / 180;
      const sensorDirX = Math.sin(angleRad);
      
      // Check collision with all traffic cars
      this.traffic.forEach(car => {
        // Simple bounding checks in Z-coordinate
        const zDiff = car.z - this.ego.z;
        if (zDiff > 0 && zDiff < sensor.range) {
          // Lateral distance check
          // At distance zDiff, calculate sensor X offset
          // Virtual lateral scale factor: approx 1.0 road coordinate unit = 700 virtual road scale
          const sensorRoadX = this.ego.x + (zDiff / 500) * sensorDirX;
          
          // Width of car in lateral coordinates: ~0.3
          if (Math.abs(sensorRoadX - car.x) < 0.22) {
            const dist = zDiff / Math.cos(angleRad);
            if (dist < sensor.distance) {
              sensor.distance = dist;
              sensor.hit = car;
            }
          }
        }
      });
    });
  }

  render() {
    this.ctx.clearRect(0, 0, this.width, this.height);

    // 1. Render Background Sky/Hills
    const grad = this.ctx.createLinearGradient(0, 0, 0, this.height);
    grad.addColorStop(0, '#040712');
    grad.addColorStop(0.55, '#0d1326'); // Horizon
    grad.addColorStop(0.56, '#0b160b'); // Grass starts
    grad.addColorStop(1, '#05070e');
    this.ctx.fillStyle = grad;
    this.ctx.fillRect(0, 0, this.width, this.height);

    // Draw grid/stars in background above horizon
    this.ctx.strokeStyle = 'rgba(0, 243, 255, 0.06)';
    this.ctx.lineWidth = 1;
    for (let i = 0; i < this.width; i += 40) {
      this.ctx.beginPath();
      this.ctx.moveTo(i, 0);
      this.ctx.lineTo(i, this.horizonY);
      this.ctx.stroke();
    }

    // 2. Draw Road Segments (bottom up)
    const egoSegmentIndex = Math.floor(this.ego.z / this.segmentLength);
    const cameraPercent = (this.ego.z % this.segmentLength) / this.segmentLength;
    
    // Accumulate curve offsets
    let dx = 0;
    let ddx = 0;
    let maxy = this.height;

    // Draw 80 segments ahead
    const renderLimit = 85;
    const projectedSegments = [];

    // First pass: project all segments
    for (let i = 0; i < renderLimit; i++) {
      const segment = this.segments[(egoSegmentIndex + i) % this.segments.length];
      
      // Wrap road curves
      const cameraX = this.ego.x * this.roadWidth;
      const cameraY = this.cameraHeight;
      const cameraZ = this.ego.z;

      // Adjust for looping coordinates
      let zOffset = 0;
      if (segment.index < egoSegmentIndex) {
        zOffset = this.segments.length * this.segmentLength;
      }

      dx += ddx;
      ddx += segment.curve;

      const p1Proj = this.project(
        { x: segment.p1.x + dx - (i === 0 ? 0 : ddx), y: segment.p1.y, z: segment.p1.z + zOffset },
        cameraX, cameraY, cameraZ
      );
      
      const p2Proj = this.project(
        { x: segment.p2.x + dx, y: segment.p2.y, z: segment.p2.z + zOffset },
        cameraX, cameraY, cameraZ
      );

      projectedSegments.push({
        segment: segment,
        p1: p1Proj,
        p2: p2Proj,
        dx: dx
      });
    }

    // Second pass: draw segments back-to-front
    for (let i = renderLimit - 2; i >= 0; i--) {
      const curr = projectedSegments[i];
      const next = projectedSegments[i + 1];

      // Skip invisible segments
      if (curr.p1.y >= maxy || curr.p2.y >= maxy || curr.p1.scale === 0 || curr.p2.scale === 0) continue;
      maxy = curr.p1.y;

      const p1 = curr.p1;
      const p2 = next.p1; // connect bottom of current to bottom of next

      const w1 = p1.scale * this.roadWidth;
      const w2 = p2.scale * this.roadWidth;
      const x1 = p1.x;
      const x2 = p2.x;
      const y1 = p1.y;
      const y2 = p2.y;

      // Colors
      const isDark = curr.segment.color === 'dark';
      const rColor = isDark ? '#141a29' : '#182033';
      const gColor = isDark ? '#080d08' : '#0a0f0a'; // grass
      const lColor = isDark ? 'rgba(0, 243, 255, 0.4)' : 'rgba(255, 255, 255, 0.05)'; // lanes

      // Draw Grass
      this.ctx.fillStyle = gColor;
      this.ctx.fillRect(0, y2, this.width, y1 - y2);

      // Draw Road Surface
      this.drawPolygon(x1 - w1, y1, x1 + w1, y1, x2 + w2, y2, x2 - w2, y2, rColor);

      // Draw Side Rumble Strips / Shoulders
      const rumbleW1 = w1 * 0.06;
      const rumbleW2 = w2 * 0.06;
      const rColorLeft = isDark ? varColor('--neon-pink') : '#1e1b4b';
      const rColorRight = isDark ? varColor('--neon-cyan') : '#1e1b4b';
      
      // Left rumble strip
      this.drawPolygon(x1 - w1, y1, x1 - w1 + rumbleW1, y1, x2 - w2 + rumbleW2, y2, x2 - w2, y2, rColorLeft);
      // Right rumble strip
      this.drawPolygon(x1 + w1 - rumbleW1, y1, x1 + w1, y1, x2 + w2, y2, x2 + w2 - rumbleW2, y2, rColorRight);

      // Draw Lane Divider Dashes
      const lanes = this.laneCount;
      const dividerW1 = w1 * 0.012;
      const dividerW2 = w2 * 0.012;
      
      for (let l = 1; l < lanes; l++) {
        // Calculate lateral offset for lane markings
        const laneOffset1 = -1 + (2 / lanes) * l;
        
        const lx1 = x1 + w1 * laneOffset1;
        const lx2 = x2 + w2 * laneOffset1;

        if (isDark) {
          // Draw lane divider dash
          this.drawPolygon(
            lx1 - dividerW1, y1, lx1 + dividerW1, y1,
            lx2 + dividerW2, y2, lx2 - dividerW2, y2,
            'rgba(0, 243, 255, 0.8)'
          );
        }
      }
    }

    // 3. Render Sensors Raycasts (visual overlay)
    if (this.ego.autopilot) {
      this.renderRaycasts(projectedSegments);
    }

    // 4. Render Traffic Vehicles in perspective
    this.traffic.forEach(car => {
      // Find segment closest to car
      const carSegmentIndex = Math.floor(car.z / this.segmentLength);
      const relativeIndex = carSegmentIndex - egoSegmentIndex;

      if (relativeIndex >= 0 && relativeIndex < renderLimit) {
        const projSeg = projectedSegments[relativeIndex];
        
        const cameraX = this.ego.x * this.roadWidth;
        const cameraY = this.cameraHeight;
        const cameraZ = this.ego.z;

        // Project traffic car position
        // Accumulate curves up to this segment
        const segmentOffset = projSeg.dx;

        const carProj = this.project(
          { x: car.x * this.roadWidth + segmentOffset, y: 0, z: car.z },
          cameraX, cameraY, cameraZ
        );

        if (carProj.scale > 0 && carProj.y > this.horizonY) {
          this.drawTrafficCar(carProj.x, carProj.y, carProj.scale, car);
        }
      }
    });

    // 5. Render Ego Car Dashboard (Cockpit / Chase View)
    this.drawEgoCar();

    // Helper functions
    function varColor(cssVar) {
      // Return hardcoded hex values to avoid document styles lookup issues in secondary threads
      if (cssVar === '--neon-cyan') return '#00f3ff';
      if (cssVar === '--neon-pink') return '#ff0055';
      return '#ffffff';
    }
  }

  drawPolygon(x1, y1, x2, y2, x3, y3, x4, y4, color) {
    this.ctx.fillStyle = color;
    this.ctx.beginPath();
    this.ctx.moveTo(x1, y1);
    this.ctx.lineTo(x2, y2);
    this.ctx.lineTo(x3, y3);
    this.ctx.lineTo(x4, y4);
    this.ctx.closePath();
    this.ctx.fill();
  }

  renderRaycasts(projectedSegments) {
    const startX = this.width / 2;
    const startY = this.height - 40;

    this.sensors.forEach(sensor => {
      const angleRad = (sensor.angle * Math.PI) / 180;
      
      // Map ray to 3D segment coordinates
      // End point is at (ego.z + sensor.distance) in length, and lateral coordinates
      const endZ = this.ego.z + sensor.distance;
      const endSegIndex = Math.floor(endZ / this.segmentLength) % this.segments.length;
      
      // Estimate segment curvature
      const relativeIndex = Math.floor(sensor.distance / this.segmentLength);
      let segmentOffset = 0;
      if (relativeIndex >= 0 && relativeIndex < projectedSegments.length) {
        segmentOffset = projectedSegments[relativeIndex].dx;
      }

      // Lateral ray position (relative to road center)
      const rayRoadX = this.ego.x + (sensor.distance / 500) * Math.sin(angleRad);
      
      const pProj = this.project(
        { x: rayRoadX * this.roadWidth + segmentOffset, y: 0, z: endZ },
        this.ego.x * this.roadWidth, this.cameraHeight, this.ego.z
      );

      if (pProj.scale > 0) {
        this.ctx.lineWidth = 2;
        
        // Color based on intersection proximity
        if (sensor.hit) {
          const hitDist = (sensor.distance - 50) / 10;
          if (hitDist < 12) {
            this.ctx.strokeStyle = 'rgba(255, 0, 85, 0.85)'; // Critical danger (pink)
            this.ctx.shadowColor = '#ff0055';
            this.ctx.shadowBlur = 10;
          } else {
            this.ctx.strokeStyle = 'rgba(255, 157, 0, 0.85)'; // Warning (orange)
            this.ctx.shadowColor = '#ff9d00';
            this.ctx.shadowBlur = 6;
          }
        } else {
          this.ctx.strokeStyle = 'rgba(0, 243, 255, 0.25)'; // Clear path (cyan)
          this.ctx.shadowBlur = 0;
        }

        this.ctx.beginPath();
        this.ctx.moveTo(startX, startY - 20);
        this.ctx.lineTo(pProj.x, pProj.y);
        this.ctx.stroke();
        
        // Draw sensor endpoint target circle
        this.ctx.fillStyle = this.ctx.strokeStyle;
        this.ctx.beginPath();
        this.ctx.arc(pProj.x, pProj.y, sensor.hit ? 6 : 3, 0, Math.PI * 2);
        this.ctx.fill();

        this.ctx.shadowBlur = 0; // Reset
      }
    });
  }

  drawTrafficCar(x, y, scale, car) {
    const w = car.width * scale;
    const h = car.height * scale;
    const carX = x - w / 2;
    const carY = y - h;

    // Outer Bounding Box (Visualizing the CV detection block)
    this.ctx.strokeStyle = car.color;
    this.ctx.lineWidth = 1.5;
    this.ctx.strokeRect(carX - 5, carY - 5, w + 10, h + 10);

    // Label: class & distance
    const dist = Math.max(0, Math.round((car.z - this.ego.z - 50) / 10));
    this.ctx.fillStyle = car.color;
    this.ctx.font = `bold ${Math.max(8, Math.round(11 * scale))}px 'Orbitron'`;
    
    let classification = car.type.toUpperCase();
    this.ctx.fillText(`${classification} [${dist}m]`, carX - 5, carY - 10);

    // Draw the vehicle vector style (Cyberpunk futuristic truck/car)
    this.ctx.fillStyle = '#111622'; // Chassis dark base
    this.ctx.fillRect(carX, carY, w, h);
    
    // Colored panel
    this.ctx.fillStyle = car.color;
    this.ctx.fillRect(carX + w * 0.1, carY + h * 0.3, w * 0.8, h * 0.5);

    // Rear Windshield
    this.ctx.fillStyle = 'rgba(0, 0, 0, 0.7)';
    this.ctx.fillRect(carX + w * 0.15, carY + h * 0.1, w * 0.7, h * 0.25);

    // Wheels
    this.ctx.fillStyle = '#080808';
    this.ctx.fillRect(carX + w * 0.05, carY + h * 0.8, w * 0.2, h * 0.25);
    this.ctx.fillRect(carX + w * 0.75, carY + h * 0.8, w * 0.2, h * 0.25);

    // Taillights (brake lights)
    const brakeGlow = this.ego.brake > 0 && car.lane === this.ego.targetLane && car.z - this.ego.z < 200;
    this.ctx.fillStyle = brakeGlow ? '#ff0000' : '#880000';
    this.ctx.fillRect(carX + w * 0.1, carY + h * 0.45, w * 0.15, h * 0.1);
    this.ctx.fillRect(carX + w * 0.75, carY + h * 0.45, w * 0.15, h * 0.1);

    if (brakeGlow) {
      this.ctx.shadowColor = '#ff0000';
      this.ctx.shadowBlur = 12;
      this.ctx.fillStyle = '#ff3333';
      this.ctx.fillRect(carX + w * 0.1, carY + h * 0.45, w * 0.15, h * 0.1);
      this.ctx.fillRect(carX + w * 0.75, carY + h * 0.45, w * 0.15, h * 0.1);
      this.ctx.shadowBlur = 0;
    }
  }

  drawEgoCar() {
    // Render Ego car at bottom center of screen
    const x = this.width / 2;
    const y = this.height;
    
    // Scale size of ego car
    const scale = 1.0;
    const w = this.ego.width * scale;
    const h = this.ego.height * scale;

    const carX = x - w / 2;
    const carY = y - h + 15; // slightly offset offscreen bottom

    // Autopilot HUD alignment indicators on top of hood
    this.ctx.strokeStyle = 'rgba(0, 243, 255, 0.1)';
    this.ctx.lineWidth = 1;
    this.ctx.beginPath();
    this.ctx.moveTo(x - 80, y - h);
    this.ctx.lineTo(x + 80, y - h);
    this.ctx.stroke();

    // Chassis base
    this.ctx.fillStyle = '#0b0f19';
    this.ctx.fillRect(carX, carY, w, h);

    // Rear bumper panel (neon accent)
    this.ctx.fillStyle = 'rgba(0, 243, 255, 0.4)';
    this.ctx.fillRect(carX + w * 0.05, carY + h * 0.4, w * 0.9, h * 0.4);

    // Rear Windshield
    this.ctx.fillStyle = 'rgba(10, 15, 25, 0.9)';
    this.ctx.fillRect(carX + w * 0.15, carY + h * 0.1, w * 0.7, h * 0.3);

    // Brake Lights
    const braking = this.ego.brake > 0;
    this.ctx.fillStyle = braking ? '#ff0055' : '#88002c';
    if (braking) {
      this.ctx.shadowColor = '#ff0055';
      this.ctx.shadowBlur = 20;
    }
    
    // Left Light
    this.ctx.fillRect(carX + w * 0.08, carY + h * 0.35, w * 0.18, h * 0.12);
    // Right Light
    this.ctx.fillRect(carX + w * 0.74, carY + h * 0.35, w * 0.18, h * 0.12);
    
    // Reset shadow
    this.ctx.shadowBlur = 0;

    // License Plate HUD Readout
    this.ctx.fillStyle = '#020406';
    this.ctx.fillRect(x - 35, carY + h * 0.55, 70, 18);
    this.ctx.strokeStyle = 'rgba(0, 243, 255, 0.3)';
    this.ctx.strokeRect(x - 35, carY + h * 0.55, 70, 18);
    this.ctx.fillStyle = varColorText(this.ego.collisionRisk);
    this.ctx.font = "bold 9px 'Orbitron'";
    this.ctx.textAlign = 'center';
    this.ctx.fillText(this.ego.collisionRisk, x, carY + h * 0.55 + 12);
    
    // Exhaust / Diffuser lights
    this.ctx.fillStyle = '#111';
    this.ctx.fillRect(carX + w * 0.3, carY + h * 0.8, w * 0.4, h * 0.15);

    function varColorText(risk) {
      if (risk === 'CRITICAL') return '#ff0055';
      if (risk === 'WARNING') return '#ff9d00';
      return '#09ff80';
    }
  }

  getTelemetry() {
    // Returns active state metrics for UI dashboards
    let nearestDist = '--';
    let nearestTarget = null;
    let minD = Infinity;

    this.traffic.forEach(car => {
      if (car.lane === this.ego.targetLane && car.z > this.ego.z) {
        const d = (car.z - this.ego.z - 50) / 10;
        if (d < minD) {
          minD = d;
          nearestDist = Math.max(0, Math.round(d)) + 'm';
          nearestTarget = car;
        }
      }
    });

    const laneOffset = (this.ego.x / 0.6) * 1.5; // Scale to meters offset (-1.5m to +1.5m)
    
    return {
      speed: Math.round(this.ego.speed),
      steering: Math.round(this.ego.steering),
      brake: Math.round(this.ego.brake),
      collisionRisk: this.ego.collisionRisk,
      ttc: this.ego.ttc === 99 ? '--' : this.ego.ttc.toFixed(1),
      nearestDist: nearestDist,
      laneOffset: laneOffset.toFixed(2),
      laneDeparture: Math.abs(laneOffset) > 0.8
    };
  }
}
window.Simulation = Simulation;

// Ensure canvas stays crisp on HiDPI displays
function getDevicePixelRatio() {
  return Math.max(1, Math.min(3, window.devicePixelRatio || 1));
}

Simulation.prototype.resizeToDisplay = function () {
  const canvas = this.canvas;
  const dpr = getDevicePixelRatio();
  const rect = canvas.getBoundingClientRect();
  if (!rect.width || !rect.height) return;

  const targetW = Math.round(rect.width * dpr);
  const targetH = Math.round(rect.height * dpr);
  if (canvas.width === targetW && canvas.height === targetH) return;

  canvas.width = targetW;
  canvas.height = targetH;
  this.width = canvas.width;
  this.height = canvas.height;
  this.horizonY = this.height * 0.55;
};

