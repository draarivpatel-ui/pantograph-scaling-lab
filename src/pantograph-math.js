/* PantographLab dependency-free affine-scaling geometry engine. */
(function (root) {
  'use strict';

  var UNIT_MM = 30.0;
  var RATIOS = [2, 3, 4];
  var LINK_BOSS_RADIUS_MM = 9.0;
  var PHI_MIN_DEG = 50.0;
  var PHI_MAX_DEG = 130.0;
  var TRACER_MIN_RADIUS_MM = 25.5;
  var TRACER_MAX_RADIUS_MM = 54.0;

  function clamp(value, low, high) {
    return Math.max(low, Math.min(high, value));
  }

  function degToRad(degrees) {
    return degrees * Math.PI / 180.0;
  }

  function radToDeg(radians) {
    return radians * 180.0 / Math.PI;
  }

  function vec(x, y) {
    return { x: x, y: y };
  }

  function add(a, b) {
    return vec(a.x + b.x, a.y + b.y);
  }

  function sub(a, b) {
    return vec(a.x - b.x, a.y - b.y);
  }

  function scale(a, factor) {
    return vec(a.x * factor, a.y * factor);
  }

  function length(a) {
    return Math.hypot(a.x, a.y);
  }

  function distance(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y);
  }

  function cross(a, b) {
    return a.x * b.y - a.y * b.x;
  }

  function dot(a, b) {
    return a.x * b.x + a.y * b.y;
  }

  function forwardPose(thetaDeg, phiDeg, ratio) {
    var theta = degToRad(thetaDeg);
    var phi = degToRad(phiDeg);
    var u = vec(Math.cos(theta), Math.sin(theta));
    var v = vec(Math.cos(theta + phi), Math.sin(theta + phi));
    var a = UNIT_MM;
    var b = UNIT_MM;
    var O = vec(0, 0);
    var A = scale(u, a);
    var C = scale(u, ratio * a);
    var B = add(C, scale(v, b));
    var P = add(A, scale(v, b));
    var Q = add(C, scale(v, ratio * b));
    return {
      O: O, A: A, C: C, B: B, P: P, Q: Q,
      u: u, v: v,
      thetaDeg: thetaDeg,
      phiDeg: phiDeg,
      ratio: ratio
    };
  }

  function unsignedAngleDeg(a, b) {
    return radToDeg(Math.atan2(Math.abs(cross(a, b)), dot(a, b)));
  }

  function poseFromTracer(point, ratio, branch) {
    var a = UNIT_MM;
    var b = UNIT_MM;
    var r = length(point);
    if (!(r > 0.0) || r > a + b + 1.0e-12) {
      throw new Error('tracer point is outside the reachable annulus');
    }
    var cosAlpha = clamp((r * r + a * a - b * b) / (2.0 * a * r), -1.0, 1.0);
    var alpha = Math.acos(cosAlpha);
    var gamma = Math.atan2(point.y, point.x);
    var theta = gamma + (branch >= 0 ? alpha : -alpha);
    var u = vec(Math.cos(theta), Math.sin(theta));
    var A = scale(u, a);
    var along = sub(point, A);
    var vLength = length(along);
    if (vLength <= 1.0e-12) {
      throw new Error('degenerate tracer branch');
    }
    var v = scale(along, 1.0 / vLength);
    var C = scale(u, ratio * a);
    var B = add(C, scale(v, b));
    var Q = add(C, scale(v, ratio * b));
    var phiDeg = unsignedAngleDeg(u, v);
    return {
      O: vec(0, 0), A: A, C: C, B: B, P: point, Q: Q,
      u: u, v: v,
      thetaDeg: radToDeg(theta),
      phiDeg: phiDeg,
      ratio: ratio,
      branch: branch >= 0 ? 1 : -1
    };
  }

  function collisionMarginMm(ratio, phiDeg) {
    return (ratio - 1.0) * UNIT_MM * Math.sin(degToRad(phiDeg)) - 2.0 * LINK_BOSS_RADIUS_MM;
  }

  function analyzePose(pose) {
    var op = length(pose.P);
    var oq = length(pose.Q);
    var closureErrors = [
      Math.abs(distance(pose.O, pose.A) - UNIT_MM),
      Math.abs(distance(pose.O, pose.C) - pose.ratio * UNIT_MM),
      Math.abs(distance(pose.C, pose.B) - UNIT_MM),
      Math.abs(distance(pose.C, pose.Q) - pose.ratio * UNIT_MM),
      Math.abs(distance(pose.A, pose.P) - UNIT_MM),
      Math.abs(distance(pose.B, pose.P) - (pose.ratio - 1.0) * UNIT_MM)
    ];
    return {
      crossMm2: cross(pose.P, pose.Q),
      absCrossMm2: Math.abs(cross(pose.P, pose.Q)),
      measuredRatio: oq / op,
      ratioError: Math.abs(oq / op - pose.ratio),
      opMm: op,
      oqMm: oq,
      phiDeg: pose.phiDeg,
      collisionMarginMm: collisionMarginMm(pose.ratio, pose.phiDeg),
      maxClosureErrorMm: Math.max.apply(null, closureErrors)
    };
  }

  function insideWorkspace(point) {
    var r = length(point);
    return r >= TRACER_MIN_RADIUS_MM && r <= TRACER_MAX_RADIUS_MM;
  }

  function clampTracerToWorkspace(point) {
    var r = length(point);
    if (!(r > 1.0e-9)) {
      return vec(40, 0);
    }
    var clampedRadius = clamp(r, TRACER_MIN_RADIUS_MM, TRACER_MAX_RADIUS_MM);
    return scale(point, clampedRadius / r);
  }

  function interpolateSquare(center, halfSide, count) {
    var corners = [
      vec(center.x - halfSide, center.y - halfSide),
      vec(center.x + halfSide, center.y - halfSide),
      vec(center.x + halfSide, center.y + halfSide),
      vec(center.x - halfSide, center.y + halfSide)
    ];
    var points = [];
    var perSide = Math.max(2, Math.floor(count / 4));
    for (var side = 0; side < 4; side += 1) {
      var a = corners[side];
      var b = corners[(side + 1) % 4];
      for (var step = 0; step < perSide; step += 1) {
        var t = step / perSide;
        points.push(vec(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
      }
    }
    points.push(points[0]);
    return points;
  }

  function samplePreset(name, count) {
    count = count || 160;
    var center = vec(40, 0);
    var points = [];
    var i;
    var t;
    if (name === 'circle') {
      for (i = 0; i <= count; i += 1) {
        t = 2.0 * Math.PI * i / count;
        points.push(vec(center.x + 9.0 * Math.cos(t), center.y + 9.0 * Math.sin(t)));
      }
    } else if (name === 'square') {
      points = interpolateSquare(center, 8.0, count);
    } else if (name === 'star') {
      var spikes = 5;
      for (i = 0; i <= spikes * 2; i += 1) {
        var radius = i % 2 === 0 ? 10.0 : 4.4;
        t = -Math.PI / 2.0 + Math.PI * i / spikes;
        points.push(vec(center.x + radius * Math.cos(t), center.y + radius * Math.sin(t)));
      }
    } else if (name === 'heart') {
      for (i = 0; i <= count; i += 1) {
        t = 2.0 * Math.PI * i / count;
        var hx = 16.0 * Math.pow(Math.sin(t), 3);
        var hy = 13.0 * Math.cos(t) - 5.0 * Math.cos(2.0 * t) - 2.0 * Math.cos(3.0 * t) - Math.cos(4.0 * t);
        points.push(vec(center.x + 0.56 * hx, center.y + 0.56 * hy));
      }
    } else if (name === 'lissajous') {
      for (i = 0; i <= count; i += 1) {
        t = 2.0 * Math.PI * i / count;
        points.push(vec(center.x + 8.0 * Math.sin(2.0 * t), center.y + 6.0 * Math.sin(3.0 * t + Math.PI / 2.0)));
      }
    }
    return points;
  }

  function polylineLength(points) {
    var total = 0;
    for (var i = 1; i < points.length; i += 1) {
      total += distance(points[i - 1], points[i]);
    }
    return total;
  }

  function interpolatePolyline(points, phase) {
    if (!points.length) {
      return vec(40, 0);
    }
    if (points.length === 1) {
      return points[0];
    }
    var total = polylineLength(points);
    if (!(total > 0)) {
      return points[0];
    }
    var target = ((phase % 1) + 1) % 1 * total;
    var walked = 0;
    for (var i = 1; i < points.length; i += 1) {
      var segment = distance(points[i - 1], points[i]);
      if (walked + segment >= target && segment > 0) {
        var local = (target - walked) / segment;
        return vec(
          points[i - 1].x + (points[i].x - points[i - 1].x) * local,
          points[i - 1].y + (points[i].y - points[i - 1].y) * local
        );
      }
      walked += segment;
    }
    return points[points.length - 1];
  }

  function scalePoints(points, factor) {
    return points.map(function (point) {
      return scale(point, factor);
    });
  }

  function formatNumber(value) {
    var text = value.toFixed(3);
    return text.replace(/\.000$/, '').replace(/(\.\d*?)0+$/, '$1');
  }

  function pathFromPoints(points) {
    if (!points.length) {
      return '';
    }
    var parts = ['M ' + formatNumber(points[0].x) + ' ' + formatNumber(-points[0].y)];
    for (var i = 1; i < points.length; i += 1) {
      parts.push('L ' + formatNumber(points[i].x) + ' ' + formatNumber(-points[i].y));
    }
    return parts.join(' ');
  }

  function boundsFor(pointSets) {
    var minX = 0;
    var maxX = 0;
    var minY = 0;
    var maxY = 0;
    pointSets.forEach(function (points) {
      points.forEach(function (point) {
        minX = Math.min(minX, point.x);
        maxX = Math.max(maxX, point.x);
        minY = Math.min(minY, -point.y);
        maxY = Math.max(maxY, -point.y);
      });
    });
    return { minX: minX, maxX: maxX, minY: minY, maxY: maxY };
  }

  function svgTemplate(inputPoints, ratio, label) {
    var outputPoints = scalePoints(inputPoints, ratio);
    var bounds = boundsFor([inputPoints, outputPoints]);
    var margin = 10.0;
    var minX = bounds.minX - margin;
    var minY = bounds.minY - margin;
    var width = Math.max(20.0, bounds.maxX - bounds.minX + 2.0 * margin);
    var height = Math.max(20.0, bounds.maxY - bounds.minY + 2.0 * margin);
    var inputPath = pathFromPoints(inputPoints);
    var outputPath = pathFromPoints(outputPoints);
    var title = label || 'PantographLab affine scaling template';
    return [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<svg xmlns="http://www.w3.org/2000/svg" version="1.1" width="' + formatNumber(width) + 'mm" height="' + formatNumber(height) + 'mm" viewBox="' + formatNumber(minX) + ' ' + formatNumber(minY) + ' ' + formatNumber(width) + ' ' + formatNumber(height) + '">',
      '  <title>' + title + '</title>',
      '  <desc>Anchor O is at (0,0). Blue is the tracer path P; orange is the pen path Q = ' + ratio + ' times P about O. Units are millimetres.</desc>',
      '  <circle cx="0" cy="0" r="1.5" fill="#111827"/>',
      '  <path d="' + inputPath + '" fill="none" stroke="#2563eb" stroke-width="0.45" stroke-linejoin="round" stroke-linecap="round"/>',
      '  <path d="' + outputPath + '" fill="none" stroke="#ea580c" stroke-width="0.45" stroke-linejoin="round" stroke-linecap="round"/>',
      '</svg>',
      ''
    ].join('\n');
  }

  function selfTest() {
    var maxCross = 0;
    var maxRatioError = 0;
    var maxClosureError = 0;
    var maxInverseError = 0;
    var minCollisionMargin = Infinity;
    var samples = 0;
    for (var ri = 0; ri < RATIOS.length; ri += 1) {
      var ratio = RATIOS[ri];
      for (var ti = 0; ti < 24; ti += 1) {
        var theta = ti * 15.0;
        for (var pi = 0; pi <= 16; pi += 1) {
          var phi = PHI_MIN_DEG + (PHI_MAX_DEG - PHI_MIN_DEG) * pi / 16.0;
          var pose = forwardPose(theta, phi, ratio);
          var analysis = analyzePose(pose);
          maxCross = Math.max(maxCross, analysis.absCrossMm2);
          maxRatioError = Math.max(maxRatioError, analysis.ratioError);
          maxClosureError = Math.max(maxClosureError, analysis.maxClosureErrorMm);
          minCollisionMargin = Math.min(minCollisionMargin, analysis.collisionMarginMm);
          var inverse = poseFromTracer(pose.P, ratio, ti % 2 === 0 ? 1 : -1);
          maxInverseError = Math.max(maxInverseError, distance(inverse.Q, pose.Q));
          samples += 1;
        }
      }
    }
    return {
      pass: maxCross < 1.0e-9 && maxRatioError < 1.0e-12 && maxClosureError < 1.0e-12 && maxInverseError < 1.0e-9 && minCollisionMargin > 0,
      samples: samples,
      maxCrossMm2: maxCross,
      maxRatioError: maxRatioError,
      maxClosureErrorMm: maxClosureError,
      maxInverseRoundTripMm: maxInverseError,
      minCollisionMarginMm: minCollisionMargin
    };
  }

  root.PantographMath = {
    UNIT_MM: UNIT_MM,
    RATIOS: RATIOS.slice(),
    LINK_BOSS_RADIUS_MM: LINK_BOSS_RADIUS_MM,
    PHI_MIN_DEG: PHI_MIN_DEG,
    PHI_MAX_DEG: PHI_MAX_DEG,
    TRACER_MIN_RADIUS_MM: TRACER_MIN_RADIUS_MM,
    TRACER_MAX_RADIUS_MM: TRACER_MAX_RADIUS_MM,
    vec: vec,
    add: add,
    sub: sub,
    scale: scale,
    length: length,
    distance: distance,
    cross: cross,
    forwardPose: forwardPose,
    poseFromTracer: poseFromTracer,
    analyzePose: analyzePose,
    collisionMarginMm: collisionMarginMm,
    insideWorkspace: insideWorkspace,
    clampTracerToWorkspace: clampTracerToWorkspace,
    samplePreset: samplePreset,
    interpolatePolyline: interpolatePolyline,
    polylineLength: polylineLength,
    scalePoints: scalePoints,
    svgTemplate: svgTemplate,
    selfTest: selfTest
  };
}(typeof window !== 'undefined' ? window : this));
