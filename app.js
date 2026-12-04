(function () {
  "use strict";

  var SCALE = 3.0;
  var CENTER_X = 380;
  var BOARD_TOP = 54;
  var BOARD_HEIGHT = 352;
  var BOARD_BOTTOM = BOARD_TOP + BOARD_HEIGHT;
  var BEAM_Y = 230;
  var DEMO_DURATION = 30000;
  var PIN_DIAMETER = 6.0;
  var INNER_SPAN = 54.0;
  var OUTER_SPAN = 100.0;
  var MIN_WIDTH = 16.821;
  var MAX_WIDTH = 94.0;
  var LIP_REFERENCE_X = -64.0;
  var OFFSET_ROW_Y = 10.0;

  var state = {
    width: 38,
    mode: "centering",
    offset: 10
  };

  function byId(id) {
    return document.getElementById(id);
  }

  var els = {
    demoButton: byId("demo-button"),
    demoProgress: byId("demo-progress"),
    demoProgressFill: byId("demo-progress-fill"),
    widthSlider: byId("width-slider"),
    widthValue: byId("width-value"),
    boardRect: byId("board-rect"),
    boardGrain: byId("board-grain"),
    boardLabel: byId("board-label"),
    leftEdge: byId("left-edge-line"),
    rightEdge: byId("right-edge-line"),
    centerline: byId("centerline"),
    scribeLine: byId("scribe-line"),
    scribeLabel: byId("scribe-label"),
    beamMotion: byId("beam-motion"),
    leftPinPad: byId("left-pin-pad"),
    rightPinPad: byId("right-pin-pad"),
    leftPin: byId("left-pin"),
    rightPin: byId("right-pin"),
    leftPinLabel: byId("left-pin-label"),
    rightPinLabel: byId("right-pin-label"),
    widthDimension: byId("width-dimension"),
    widthDimensionLabel: byId("width-dimension-label"),
    offsetDimension: byId("offset-dimension"),
    offsetDimensionLabel: byId("offset-dimension-label"),
    fitWarning: byId("fit-warning"),
    phaseLabel: byId("phase-label"),
    phaseDetail: byId("phase-detail"),
    readoutWidth: byId("readout-width"),
    readoutPair: byId("readout-pair"),
    readoutSpan: byId("readout-span"),
    readoutTwist: byId("readout-twist"),
    readoutMidpoint: byId("readout-midpoint"),
    readoutOffset: byId("readout-offset")
  };

  var offsetValues = [5, 10, 15, 20];
  var offsetLabels = {};
  offsetValues.forEach(function (offset) {
    offsetLabels[offset] = byId("offset-label-" + offset);
  });

  function formatNumber(value, digits) {
    return Number(value).toFixed(digits);
  }

  function ease01(t) {
    var clamped = Math.max(0, Math.min(1, t));
    return clamped * clamped * (3 - 2 * clamped);
  }

  function interpolate(a, b, t) {
    return a + (b - a) * ease01(t);
  }

  function activeSpan(width) {
    return width <= 48 ? INNER_SPAN : OUTER_SPAN;
  }

  function twistDegrees(width, span) {
    var ratio = Math.min(1, (width + PIN_DIAMETER) / span);
    return Math.acos(ratio) * 180 / Math.PI;
  }

  function geometryFor(current) {
    var halfWidthPx = current.width * SCALE * 0.5;
    var left = CENTER_X - halfWidthPx;
    var right = CENTER_X + halfWidthPx;
    var span = activeSpan(current.width);
    var twist = twistDegrees(current.width, span);
    var beamX = CENTER_X;
    var beamAngle = twist;
    var scribeX = CENTER_X;

    if (current.mode === "offset") {
      beamAngle = 0;
      beamX = left - LIP_REFERENCE_X * SCALE;
      scribeX = left + current.offset * SCALE;
    }

    return {
      left: left,
      right: right,
      span: span,
      twist: twist,
      beamX: beamX,
      beamAngle: beamAngle,
      scribeX: scribeX,
      transversePinSpanMm: current.width + PIN_DIAMETER
    };
  }

  function setLine(element, x1, y1, x2, y2) {
    element.setAttribute("x1", x1);
    element.setAttribute("y1", y1);
    element.setAttribute("x2", x2);
    element.setAttribute("y2", y2);
  }

  function setCircle(element, cx, cy) {
    element.setAttribute("cx", cx);
    element.setAttribute("cy", cy);
  }

  function transformPoint(localX, localY, originX, originY, angleDegrees) {
    var theta = angleDegrees * Math.PI / 180;
    var c = Math.cos(theta);
    var s = Math.sin(theta);
    return {
      x: originX + (localX * c - localY * s) * SCALE,
      y: originY + (localX * s + localY * c) * SCALE
    };
  }

  function setPhase(key, title, detail) {
    if (setPhase.lastKey === key) {
      return;
    }
    setPhase.lastKey = key;
    els.phaseLabel.textContent = title;
    els.phaseDetail.textContent = detail;
  }

  function inferBoardLabel(width) {
    if (Math.abs(width - 18) < 0.01) {
      return "18 mm plywood";
    }
    if (Math.abs(width - 38) < 0.01) {
      return "38 mm 2x4";
    }
    if (Math.abs(width - 72) < 0.01) {
      return "72 mm rail";
    }
    return formatNumber(width, 1) + " mm custom stock";
  }

  function updatePressedButtons() {
    document.querySelectorAll(".preset-button").forEach(function (button) {
      button.classList.toggle("is-active", Number(button.getAttribute("data-width")) === state.width);
    });
    document.querySelectorAll(".mode-button").forEach(function (button) {
      var active = button.getAttribute("data-mode") === state.mode;
      button.classList.toggle("is-active", active);
      button.setAttribute("aria-pressed", active ? "true" : "false");
    });
    document.querySelectorAll(".offset-button").forEach(function (button) {
      button.classList.toggle("is-active", Number(button.getAttribute("data-offset")) === state.offset);
    });
  }

  function render() {
    var geom = geometryFor(state);
    var theta = geom.beamAngle * Math.PI / 180;
    var c = Math.cos(theta) * SCALE;
    var s = Math.sin(theta) * SCALE;
    var matrix = "matrix(" + c + " " + s + " " + (-s) + " " + c + " " + geom.beamX + " " + BEAM_Y + ")";
    var boardWidthPx = geom.right - geom.left;

    els.widthSlider.value = state.width;
    els.widthValue.textContent = formatNumber(state.width, 3) + " mm";
    els.boardRect.setAttribute("x", geom.left);
    els.boardRect.setAttribute("width", boardWidthPx);
    els.boardGrain.setAttribute("x", geom.left);
    els.boardGrain.setAttribute("width", boardWidthPx);
    els.boardLabel.textContent = inferBoardLabel(state.width);

    setLine(els.leftEdge, geom.left, BOARD_TOP, geom.left, BOARD_BOTTOM);
    setLine(els.rightEdge, geom.right, BOARD_TOP, geom.right, BOARD_BOTTOM);
    setLine(els.centerline, CENTER_X, BOARD_TOP, CENTER_X, BOARD_BOTTOM);
    setLine(els.scribeLine, geom.scribeX, BOARD_TOP + 4, geom.scribeX, BOARD_BOTTOM - 2);
    els.scribeLabel.setAttribute("x", geom.scribeX);
    els.scribeLabel.textContent = state.mode === "offset" ? "offset scribe line" : "center scribe line";
    els.beamMotion.setAttribute("transform", matrix);

    var pinU = geom.span * 0.5;
    var leftPinPos = transformPoint(-pinU, 0, geom.beamX, BEAM_Y, geom.beamAngle);
    var rightPinPos = transformPoint(pinU, 0, geom.beamX, BEAM_Y, geom.beamAngle);
    setCircle(els.leftPinPad, leftPinPos.x, leftPinPos.y);
    setCircle(els.rightPinPad, rightPinPos.x, rightPinPos.y);
    setCircle(els.leftPin, leftPinPos.x, leftPinPos.y);
    setCircle(els.rightPin, rightPinPos.x, rightPinPos.y);
    els.leftPinLabel.setAttribute("x", leftPinPos.x);
    els.leftPinLabel.setAttribute("y", leftPinPos.y - 17);
    els.rightPinLabel.setAttribute("x", rightPinPos.x);
    els.rightPinLabel.setAttribute("y", rightPinPos.y - 17);
    [els.leftPinPad, els.rightPinPad, els.leftPin, els.rightPin, els.leftPinLabel, els.rightPinLabel].forEach(function (element) {
      element.classList.toggle("pin-dimmed", state.mode === "offset");
    });

    document.querySelectorAll(".guide-bore").forEach(function (bore) {
      var boreX = Number(bore.getAttribute("data-x"));
      var active = state.mode === "centering" && Math.abs(Math.abs(boreX) - geom.span * 0.5) < 0.001;
      bore.classList.toggle("is-active-pair", active);
      bore.classList.toggle("is-dimmed", state.mode === "offset");
    });

    offsetValues.forEach(function (offset) {
      var label = offsetLabels[offset];
      var localX = LIP_REFERENCE_X + offset;
      var point = transformPoint(localX, OFFSET_ROW_Y, geom.beamX, BEAM_Y, geom.beamAngle);
      label.setAttribute("x", point.x);
      label.setAttribute("y", point.y + 15);
      label.classList.toggle("is-active", state.mode === "offset" && state.offset === offset);
      label.classList.toggle("is-hidden", state.mode !== "offset" || offset > state.width);
    });

    setLine(els.widthDimension, geom.left, 452, geom.right, 452);
    els.widthDimensionLabel.textContent = "width " + formatNumber(state.width, 3) + " mm";

    if (state.mode === "offset") {
      var x1 = geom.left;
      var x2 = geom.scribeX;
      setLine(els.offsetDimension, x1, 438, x2, 438);
      els.offsetDimensionLabel.setAttribute("x", (x1 + x2) * 0.5);
      els.offsetDimensionLabel.textContent = formatNumber(state.offset, 0) + " mm from lip edge";
      els.offsetDimension.classList.add("is-visible");
      els.offsetDimensionLabel.classList.add("is-visible");
    } else {
      els.offsetDimension.classList.remove("is-visible");
      els.offsetDimensionLabel.classList.remove("is-visible");
    }

    if (state.mode === "offset" && state.offset > state.width) {
      els.fitWarning.textContent = "Selected offset is wider than this stock; choose a wider board or smaller offset.";
    } else {
      els.fitWarning.textContent = "";
    }

    els.readoutWidth.textContent = formatNumber(state.width, 3) + " mm";
    els.readoutPair.textContent = geom.span === INNER_SPAN ? "inner" : "outer";
    els.readoutSpan.textContent = formatNumber(geom.span, 1) + " mm";
    els.readoutTwist.textContent = state.mode === "centering" ? formatNumber(geom.twist, 1) + " deg" : "0 deg";
    els.readoutMidpoint.textContent = state.mode === "centering" ? "0.000 mm ideal" : "not used";
    els.readoutOffset.textContent = state.mode === "offset" ? formatNumber(state.offset, 0) + " mm from lip" : "centerline";

    updatePressedButtons();
  }

  function setWidth(width) {
    state.width = Math.max(MIN_WIDTH, Math.min(MAX_WIDTH, Number(width)));
    render();
  }

  function setMode(mode) {
    state.mode = mode;
    if (mode === "centering") {
      setPhase(
        "manual-center",
        "Manual two-pin centering check",
        "This concept visualization does not measure a printed part. It shows ideal fixed-pin geometry before print error."
      );
    } else {
      setPhase(
        "manual-offset",
        "Manual lip-offset check",
        "The downward lip face is flush with the reference edge. The active small lead hole is the selected distance inside it."
      );
    }
    render();
  }

  document.querySelectorAll(".preset-button").forEach(function (button) {
    button.addEventListener("click", function () {
      setWidth(button.getAttribute("data-width"));
    });
  });

  document.querySelectorAll(".mode-button").forEach(function (button) {
    button.addEventListener("click", function () {
      setMode(button.getAttribute("data-mode"));
    });
  });

  document.querySelectorAll(".offset-button").forEach(function (button) {
    button.addEventListener("click", function () {
      state.offset = Number(button.getAttribute("data-offset"));
      setMode("offset");
    });
  });

  els.widthSlider.addEventListener("input", function () {
    setWidth(els.widthSlider.value);
  });

  function demoFrame(elapsed) {
    if (elapsed < 3000) {
      state.mode = "centering";
      state.width = 18;
      setPhase(
        "demo-18",
        "18 mm plywood on the inner pin pair",
        "At this width the rigid beam twists to about 63.6 degrees. The 6 mm pin diameter is included in the span model."
      );
    } else if (elapsed < 6000) {
      state.mode = "centering";
      state.width = interpolate(18, 38, (elapsed - 3000) / 3000);
      setPhase(
        "demo-grow-38",
        "Transition: 18 mm to 38 mm",
        "The rigid beam untwists while the bore remains at the ideal midpoint of the fixed pin pair."
      );
    } else if (elapsed < 9000) {
      state.mode = "centering";
      state.width = 38;
      setPhase(
        "demo-38",
        "38 mm 2x4 on the inner pin pair",
        "The transverse pin-center span is 44.0 mm: 38 mm of stock plus one 6 mm pin diameter."
      );
    } else if (elapsed < 12000) {
      state.mode = "centering";
      state.width = interpolate(38, 72, (elapsed - 9000) / 3000);
      setPhase(
        "demo-grow-72",
        "Transition toward the outer pin pair",
        "Above 48 mm the same two pins belong in the outer 100 mm hole pair."
      );
    } else if (elapsed < 15500) {
      state.mode = "centering";
      state.width = 72;
      setPhase(
        "demo-72",
        "72 mm rail on the outer pin pair",
        "The beam twist is about 38.7 degrees in the ideal geometric model."
      );
    } else if (elapsed < 17000) {
      state.mode = "centering";
      state.width = 72;
      setPhase(
        "demo-mode-change",
        "Switching to parallel edge-offset marking",
        "Offset mode uses the downward end lip and the 2.6 mm indexed lead holes, not the centering pins."
      );
    } else {
      state.mode = "offset";
      state.width = 72;
      var offsets = [5, 10, 15, 20];
      var index = Math.min(3, Math.floor((elapsed - 17000) / 3250));
      state.offset = offsets[index];
      setPhase(
        "demo-offset-" + state.offset,
        state.offset + " mm edge-offset hole",
        "The lip face is flush with the left edge, so the selected lead hole is exactly " + state.offset + " mm inside it in the CAD geometry."
      );
    }
    render();
  }

  function runDemo() {
    var start = performance.now();
    els.demoButton.disabled = true;
    els.demoButton.textContent = "Running 30s Judge Demo";
    setPhase(
      "demo-start",
      "Starting 30 second judge demo",
      "The demo will sweep 18 mm plywood, a 38 mm 2x4, a 72 mm rail, and all four indexed edge-offset holes."
    );

    function tick(now) {
      var elapsed = Math.min(DEMO_DURATION, now - start);
      els.demoProgress.value = elapsed;
      els.demoProgressFill.style.width = formatNumber((elapsed / DEMO_DURATION) * 100, 2) + "%";
      demoFrame(elapsed);
      if (elapsed < DEMO_DURATION) {
        requestAnimationFrame(tick);
      } else {
        els.demoButton.disabled = false;
        els.demoButton.textContent = "Run 30s Judge Demo";
        setPhase(
          "demo-complete",
          "Demo complete: rigid centering and offsets visualized",
          "The animation is a geometric concept model. No printed-part accuracy, fit, or manufacturing error is claimed."
        );
      }
    }

    requestAnimationFrame(tick);
  }

  els.demoButton.addEventListener("click", runDemo);

  render();
}());
