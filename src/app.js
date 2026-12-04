/* PantographLab offline canvas studio. No network, packages, or external fonts. */
(function () {
  'use strict';

  var M = window.PantographMath;

  function byId(id) {
    return document.getElementById(id);
  }

  function formatFixed(value, digits) {
    return Number(value).toFixed(digits);
  }

  function formatScientific(value) {
    if (value === 0) {
      return '0';
    }
    return value.toExponential(2);
  }

  var canvas;
  var ctx;
  var prefersReducedMotion = typeof window.matchMedia === 'function' && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  var state = {
    ratio: 2,
    branch: -1,
    preset: 'circle',
    playing: !prefersReducedMotion,
    phase: 0,
    speedPercent: 14,
    inputTrail: [],
    tracer: M.vec(40, 0),
    dragging: false,
    lastTimestamp: 0,
    lastAudit: null
  };

  function currentTemplate() {
    return M.samplePreset(state.preset, 180);
  }

  function viewScale() {
    if (state.ratio === 2) {
      return 3.0;
    }
    if (state.ratio === 3) {
      return 2.15;
    }
    return 1.55;
  }

  function origin() {
    return { x: canvas.width / 2, y: canvas.height / 2 };
  }

  function worldToScreen(point) {
    var scale = viewScale();
    var zero = origin();
    return {
      x: zero.x + point.x * scale,
      y: zero.y - point.y * scale
    };
  }

  function screenToWorld(point) {
    var scale = viewScale();
    var zero = origin();
    return M.vec((point.x - zero.x) / scale, (zero.y - point.y) / scale);
  }

  function clearCanvas() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    var gradient = ctx.createLinearGradient(0, 0, 0, canvas.height);
    gradient.addColorStop(0, '#f8fafc');
    gradient.addColorStop(1, '#eef2ff');
    ctx.fillStyle = gradient;
    ctx.fillRect(0, 0, canvas.width, canvas.height);
  }

  function drawWorldCircle(center, radiusMm, strokeStyle, lineWidth, dash) {
    var c = worldToScreen(center);
    ctx.save();
    ctx.beginPath();
    ctx.arc(c.x, c.y, radiusMm * viewScale(), 0, Math.PI * 2);
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    if (dash) {
      ctx.setLineDash(dash);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawGrid() {
    var scale = viewScale();
    var zero = origin();
    ctx.save();
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.13)';
    ctx.lineWidth = 1;
    for (var mm = -210; mm <= 210; mm += 30) {
      var x = zero.x + mm * scale;
      var y = zero.y - mm * scale;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, canvas.height);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(canvas.width, y);
      ctx.stroke();
    }
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.28)';
    ctx.beginPath();
    ctx.moveTo(0, zero.y);
    ctx.lineTo(canvas.width, zero.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(zero.x, 0);
    ctx.lineTo(zero.x, canvas.height);
    ctx.stroke();
    ctx.restore();
  }

  function drawWorkspace() {
    drawWorldCircle(M.vec(0, 0), M.TRACER_MIN_RADIUS_MM, 'rgba(37, 99, 235, 0.35)', 1.4, [5, 5]);
    drawWorldCircle(M.vec(0, 0), M.TRACER_MAX_RADIUS_MM, 'rgba(37, 99, 235, 0.35)', 1.4, [5, 5]);
    drawWorldCircle(M.vec(0, 0), M.TRACER_MIN_RADIUS_MM * state.ratio, 'rgba(234, 88, 12, 0.25)', 1.2, [3, 7]);
    drawWorldCircle(M.vec(0, 0), M.TRACER_MAX_RADIUS_MM * state.ratio, 'rgba(234, 88, 12, 0.25)', 1.2, [3, 7]);
  }

  function drawPolyline(points, color, width, alpha) {
    if (points.length < 2) {
      return;
    }
    ctx.save();
    ctx.globalAlpha = alpha === undefined ? 1 : alpha;
    ctx.beginPath();
    var first = worldToScreen(points[0]);
    ctx.moveTo(first.x, first.y);
    for (var i = 1; i < points.length; i += 1) {
      var point = worldToScreen(points[i]);
      ctx.lineTo(point.x, point.y);
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.stroke();
    ctx.restore();
  }

  function drawSegment(a, b, color, widthMm, alpha) {
    var sa = worldToScreen(a);
    var sb = worldToScreen(b);
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.beginPath();
    ctx.moveTo(sa.x, sa.y);
    ctx.lineTo(sb.x, sb.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = Math.max(2, widthMm * viewScale());
    ctx.lineCap = 'round';
    ctx.stroke();
    ctx.restore();
  }

  function drawCenterLine(a, b, color) {
    var sa = worldToScreen(a);
    var sb = worldToScreen(b);
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(sa.x, sa.y);
    ctx.lineTo(sb.x, sb.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.restore();
  }

  function drawPoint(point, radiusMm, fill, stroke, label, labelDx, labelDy) {
    var screen = worldToScreen(point);
    ctx.save();
    ctx.beginPath();
    ctx.arc(screen.x, screen.y, Math.max(3, radiusMm * viewScale()), 0, Math.PI * 2);
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 1.6;
    ctx.strokeStyle = stroke;
    ctx.stroke();
    if (label) {
      ctx.font = '700 13px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
      ctx.fillStyle = '#0f172a';
      ctx.fillText(label, screen.x + (labelDx || 8), screen.y + (labelDy || -8));
    }
    ctx.restore();
  }

  function drawHole(point, active) {
    var screen = worldToScreen(point);
    var radius = Math.max(2.5, 2.3 * viewScale());
    ctx.save();
    ctx.beginPath();
    ctx.arc(screen.x, screen.y, radius, 0, Math.PI * 2);
    ctx.fillStyle = active ? '#111827' : 'rgba(255,255,255,0.88)';
    ctx.fill();
    ctx.lineWidth = active ? 1.8 : 1.1;
    ctx.strokeStyle = active ? '#facc15' : '#475569';
    ctx.stroke();
    ctx.restore();
  }

  function pointAlong(start, direction, distanceMm) {
    return M.add(start, M.scale(direction, distanceMm));
  }

  function directionBetween(a, b) {
    var delta = M.sub(b, a);
    var length = M.length(delta);
    return length > 0 ? M.scale(delta, 1 / length) : M.vec(1, 0);
  }

  function drawIndexedHoles(start, direction, activeDistances, maxDistance) {
    for (var x = 0; x <= maxDistance + 0.001; x += 30) {
      var active = activeDistances.some(function (candidate) {
        return Math.abs(candidate - x) < 0.001;
      });
      drawHole(pointAlong(start, direction, x), active);
    }
  }

  function drawLinkage(pose) {
    var widthMm = 18.0;
    var link1End = M.add(pose.O, M.scale(pose.u, 120));
    var link2End = M.add(pose.C, M.scale(pose.v, 120));
    var link4End = M.add(pose.B, M.scale(pose.u, -90));

    drawSegment(pose.O, link1End, '#f59e0b', widthMm, 0.34);
    drawSegment(pose.A, pose.P, '#2563eb', widthMm, 0.30);
    drawSegment(pose.C, link2End, '#059669', widthMm, 0.30);
    drawSegment(pose.B, link4End, '#7c3aed', widthMm, 0.36);

    drawCenterLine(pose.O, link1End, '#92400e');
    drawCenterLine(pose.C, link2End, '#065f46');
    drawCenterLine(pose.A, pose.P, '#1d4ed8');
    drawCenterLine(pose.B, link4End, '#5b21b6');

    drawIndexedHoles(pose.O, pose.u, [0, 30, 30 * state.ratio], 120);
    drawIndexedHoles(pose.C, pose.v, [0, 30, 30 * state.ratio], 120);
    var dirBP = directionBetween(pose.B, pose.P);
    drawIndexedHoles(pose.B, dirBP, [0, 30 * (state.ratio - 1)], 90);

    drawPoint(pose.O, 3.15, '#111827', '#f8fafc', 'O anchor', 10, 14);
    drawPoint(pose.P, 3.15, '#2563eb', '#eff6ff', 'P tracer', 10, 14);
    drawPoint(pose.Q, 3.15, '#ea580c', '#fff7ed', 'Q pen', 10, 14);
    drawPoint(pose.A, 2.0, '#f8fafc', '#1d4ed8', 'A', 7, -7);
    drawPoint(pose.B, 2.0, '#f8fafc', '#5b21b6', 'B', 7, -7);
    drawPoint(pose.C, 2.0, '#f8fafc', '#047857', 'C', 7, -7);
  }

  function drawCollinearityRay(pose) {
    var scaleFactor = state.ratio * M.TRACER_MAX_RADIUS_MM + 8;
    var directionLength = M.length(pose.P);
    if (!(directionLength > 0)) {
      return;
    }
    var direction = M.scale(pose.P, 1 / directionLength);
    var far = M.scale(direction, scaleFactor);
    drawSegment(pose.O, far, '#dc2626', 0.45, 0.9);
  }

  function roundedRectPath(x, y, width, height, radius) {
    ctx.moveTo(x + radius, y);
    ctx.lineTo(x + width - radius, y);
    ctx.quadraticCurveTo(x + width, y, x + width, y + radius);
    ctx.lineTo(x + width, y + height - radius);
    ctx.quadraticCurveTo(x + width, y + height, x + width - radius, y + height);
    ctx.lineTo(x + radius, y + height);
    ctx.quadraticCurveTo(x, y + height, x, y + height - radius);
    ctx.lineTo(x, y + radius);
    ctx.quadraticCurveTo(x, y, x + radius, y);
  }

  function drawLegend() {
    ctx.save();
    ctx.fillStyle = 'rgba(255, 255, 255, 0.86)';
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    roundedRectPath(14, 14, 286, 102, 12);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#0f172a';
    ctx.font = '700 14px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
    ctx.fillText('Affine scaling proof in motion', 28, 38);
    ctx.font = '12px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
    ctx.fillStyle = '#334155';
    ctx.fillText('blue path: tracer P', 28, 60);
    ctx.fillText('orange path: pen Q = kP about O', 28, 78);
    ctx.fillText('red ray: collinearity check O-P-Q', 28, 96);
    ctx.restore();
  }

  function draw() {
    clearCanvas();
    drawGrid();
    drawWorkspace();

    var template = currentTemplate();
    if (template.length > 1) {
      drawPolyline(template, '#2563eb', 1.4, 0.22);
      drawPolyline(M.scalePoints(template, state.ratio), '#ea580c', 1.4, 0.20);
    }

    var outputTrail = M.scalePoints(state.inputTrail, state.ratio);
    drawPolyline(state.inputTrail, '#1d4ed8', 2.6, 0.9);
    drawPolyline(outputTrail, '#ea580c', 2.8, 0.9);

    var pose = M.poseFromTracer(state.tracer, state.ratio, state.branch);
    drawCollinearityRay(pose);
    drawLinkage(pose);
    drawLegend();
    return pose;
  }

  function appendTrace(point) {
    var last = state.inputTrail[state.inputTrail.length - 1];
    if (!last || M.distance(last, point) > 0.12) {
      state.inputTrail.push(point);
      if (state.inputTrail.length > 3600) {
        state.inputTrail.shift();
      }
    }
  }

  function resetTrace() {
    state.inputTrail = [];
    state.phase = 0;
    if (state.preset !== 'freehand') {
      state.tracer = M.interpolatePolyline(currentTemplate(), 0);
      appendTrace(state.tracer);
    } else {
      state.tracer = M.vec(40, 0);
    }
    updateTrailCount();
  }

  function updateTrailCount() {
    byId('trail-count').textContent = String(state.inputTrail.length) + ' recorded tracer samples';
  }

  function updateReadouts(pose) {
    var analysis = M.analyzePose(pose);
    byId('ratio-readout').textContent = formatFixed(analysis.measuredRatio, 9) + 'x';
    byId('ratio-error').textContent = formatScientific(analysis.ratioError);
    byId('cross-error').textContent = formatScientific(analysis.absCrossMm2) + ' mm^2';
    byId('tracer-radius').textContent = formatFixed(analysis.opMm, 3) + ' mm';
    byId('pen-radius').textContent = formatFixed(analysis.oqMm, 3) + ' mm';
    byId('phi-readout').textContent = formatFixed(analysis.phiDeg, 3) + ' deg';
    byId('collision-margin').textContent = formatFixed(analysis.collisionMarginMm, 3) + ' mm';
    byId('closure-error').textContent = formatScientific(analysis.maxClosureErrorMm) + ' mm';
    byId('active-hole-map').textContent = 'C/Q hole ' + formatFixed(30 * state.ratio, 0) + ' mm; link-4 end hole ' + formatFixed(30 * (state.ratio - 1), 0) + ' mm';
    return analysis;
  }

  function renderAudit(audit) {
    state.lastAudit = audit;
    byId('header-ratio').textContent = '2x / 3x / 4x exact';
    byId('header-cross').textContent = formatScientific(audit.maxCrossMm2) + ' mm^2';
    byId('header-collision').textContent = formatFixed(audit.minCollisionMarginMm, 3) + ' mm margin';
    byId('selftest-detail').textContent = audit.samples + ' poses; ratio error ' + formatScientific(audit.maxRatioError) + '; inverse round trip ' + formatScientific(audit.maxInverseRoundTripMm) + ' mm';
  }

  function runSelfTest() {
    var audit = M.selfTest();
    renderAudit(audit);
    if (audit.pass) {
      byId('status-line').textContent = 'Offline self-tests passed: collinearity, exact ratio, closure, inverse solve, and positive collision margin.';
    } else {
      byId('status-line').textContent = 'Self-test failed. Inspect the numeric audit before using the model.';
    }
    return audit;
  }

  function animationStep(timestamp) {
    if (!state.lastTimestamp) {
      state.lastTimestamp = timestamp;
    }
    var dt = Math.min(0.08, Math.max(0, (timestamp - state.lastTimestamp) / 1000));
    state.lastTimestamp = timestamp;

    if (state.playing && state.preset !== 'freehand' && !state.dragging) {
      var previous = state.phase;
      state.phase = (state.phase + dt * state.speedPercent / 100) % 1;
      if (state.phase < previous) {
        state.inputTrail = [];
      }
      state.tracer = M.interpolatePolyline(currentTemplate(), state.phase);
      appendTrace(state.tracer);
    }

    var pose = draw();
    updateReadouts(pose);
    updateTrailCount();
    window.requestAnimationFrame(animationStep);
  }

  function canvasPointFromEvent(event) {
    var rect = canvas.getBoundingClientRect();
    return {
      x: (event.clientX - rect.left) * canvas.width / rect.width,
      y: (event.clientY - rect.top) * canvas.height / rect.height
    };
  }

  function beginDrawing(event) {
    var world = screenToWorld(canvasPointFromEvent(event));
    if (M.length(world) > M.TRACER_MAX_RADIUS_MM * 1.2) {
      return;
    }
    state.dragging = true;
    try {
      canvas.setPointerCapture(event.pointerId);
    } catch (error) {
      /* Synthetic or legacy pointer events may not be capturable. */
    }
    state.preset = 'freehand';
    byId('preset-select').value = 'freehand';
    state.playing = false;
    byId('play-pause').textContent = 'Resume preset motion';
    state.inputTrail = [];
    state.tracer = M.clampTracerToWorkspace(world);
    appendTrace(state.tracer);
    byId('status-line').textContent = 'Freehand tracer input active. The pen path is the exact homothetic image Q = kP.';
    event.preventDefault();
  }

  function continueDrawing(event) {
    if (!state.dragging) {
      return;
    }
    var world = screenToWorld(canvasPointFromEvent(event));
    state.tracer = M.clampTracerToWorkspace(world);
    appendTrace(state.tracer);
    event.preventDefault();
  }

  function endDrawing(event) {
    if (!state.dragging) {
      return;
    }
    state.dragging = false;
    try {
      canvas.releasePointerCapture(event.pointerId);
    } catch (error) {
      /* Pointer capture may already be released by the browser. */
    }
  }

  function exportSvg() {
    var source = state.inputTrail.length > 2 ? state.inputTrail : currentTemplate();
    if (!source.length) {
      source = [M.vec(40, 0)];
    }
    var svg = M.svgTemplate(source, state.ratio, 'PantographLab ' + state.ratio + 'x template');
    var blob = new Blob([svg], { type: 'image/svg+xml' });
    var url = URL.createObjectURL(blob);
    var link = document.createElement('a');
    link.href = url;
    link.download = 'pantograph_affine_template_' + state.ratio + 'x.svg';
    document.body.appendChild(link);
    link.click();
    link.remove();
    window.setTimeout(function () {
      URL.revokeObjectURL(url);
    }, 1000);
    byId('status-line').textContent = 'SVG template exported locally. No data left this browser.';
  }

  function bindControls() {
    byId('scale-select').addEventListener('change', function (event) {
      state.ratio = Number(event.target.value);
      byId('status-line').textContent = 'Scale changed to ' + state.ratio + 'x. Use the ' + (30 * state.ratio) + ' mm indexed C/Q holes.';
    });
    byId('branch-select').addEventListener('change', function (event) {
      state.branch = Number(event.target.value);
    });
    byId('preset-select').addEventListener('change', function (event) {
      state.preset = event.target.value;
      state.playing = state.preset !== 'freehand';
      byId('play-pause').textContent = state.playing ? 'Pause preset motion' : 'Resume preset motion';
      resetTrace();
    });
    byId('speed-slider').addEventListener('input', function (event) {
      state.speedPercent = Number(event.target.value);
      byId('speed-value').textContent = formatFixed(state.speedPercent, 0) + ' percent/s';
    });
    byId('play-pause').addEventListener('click', function () {
      state.playing = !state.playing;
      if (state.preset === 'freehand') {
        state.preset = 'circle';
        byId('preset-select').value = 'circle';
        resetTrace();
        state.playing = true;
      }
      byId('play-pause').textContent = state.playing ? 'Pause preset motion' : 'Resume preset motion';
    });
    byId('reset-trace').addEventListener('click', function () {
      resetTrace();
      byId('status-line').textContent = 'Trace reset. The mathematical template remains deterministic.';
    });
    byId('self-test').addEventListener('click', runSelfTest);
    byId('export-svg').addEventListener('click', exportSvg);
    canvas.addEventListener('pointerdown', beginDrawing);
    canvas.addEventListener('pointermove', continueDrawing);
    canvas.addEventListener('pointerup', endDrawing);
    canvas.addEventListener('pointercancel', endDrawing);
  }

  function init() {
    canvas = byId('pantograph-canvas');
    ctx = canvas.getContext('2d');
    bindControls();
    if (prefersReducedMotion) {
      byId('play-pause').textContent = 'Resume preset motion';
    }
    resetTrace();
    runSelfTest();
    window.requestAnimationFrame(animationStep);
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
}());
