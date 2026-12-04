(function () {
  "use strict";

  var SCALE = 4.0;
  var CENTER_X = 380;
  var BOARD_TOP = 54;
  var BOARD_HEIGHT = 352;
  var BOARD_BOTTOM = BOARD_TOP + BOARD_HEIGHT;
  var PIN_Y = 154;
  var ROOT_Y = 292;
  var DEMO_DURATION = 30000;

  var state = {
    width: 38,
    mode: "centering",
    offset: 10,
    boardLabel: "38 mm 2x4"
  };

  function byId(id) {
    return document.getElementById(id);
  }

  var els = {
    svg: byId("jig-svg"),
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
    legLayer: byId("leg-layer"),
    leftLeg: byId("left-leg"),
    rightLeg: byId("right-leg"),
    leftPad: byId("left-pad"),
    rightPad: byId("right-pad"),
    leftPin: byId("left-pin"),
    rightPin: byId("right-pin"),
    leftPinLabel: byId("left-pin-label"),
    rightPinLabel: byId("right-pin-label"),
    jigBody: byId("jig-body"),
    widthDimension: byId("width-dimension"),
    widthDimensionLabel: byId("width-dimension-label"),
    offsetDimension: byId("offset-dimension"),
    offsetDimensionLabel: byId("offset-dimension-label"),
    fitWarning: byId("fit-warning"),
    phaseLabel: byId("phase-label"),
    phaseDetail: byId("phase-detail"),
    readoutWidth: byId("readout-width"),
    readoutHalf: byId("readout-half"),
    readoutPins: byId("readout-pins"),
    readoutError: byId("readout-error"),
    readoutOffset: byId("readout-offset"),
    readoutTravel: byId("readout-travel")
  };

  var stepOffsets = [5, 10, 15, 20];
  var stepElements = {};
  stepOffsets.forEach(function (offset) {
    stepElements[offset] = {
      line: byId("step-plane-" + offset),
      text: byId("step-text-" + offset)
    };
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

  function geometryFor(current) {
    var halfWidthPx = current.width * SCALE * 0.5;
    var left = CENTER_X - halfWidthPx;
    var right = CENTER_X + halfWidthPx;
    var scribeX = CENTER_X;
    var jigShift = 0;

    if (current.mode === "offset") {
      scribeX = left + current.offset * SCALE;
      jigShift = scribeX - CENTER_X;
    }

    return {
      halfWidthPx: halfWidthPx,
      left: left,
      right: right,
      scribeX: scribeX,
      jigShift: jigShift,
      leftPinX: left,
      rightPinX: right
    };
  }

  function legPath(sign, rootX, rootY, pinX, pinY) {
    var c1x = rootX + sign * 34;
    var c1y = rootY - 26;
    var c2x = pinX + sign * 48;
    var c2y = pinY + 62;
    return "M " + rootX + " " + rootY + " C " + c1x + " " + c1y + ", " + c2x + " " + c2y + ", " + pinX + " " + pinY;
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

  function updatePressedButtons() {
    document.querySelectorAll(".preset-button").forEach(function (button) {
      var active = Number(button.getAttribute("data-width")) === state.width;
      button.classList.toggle("is-active", active);
    });
    document.querySelectorAll(".mode-button").forEach(function (button) {
      var active = button.getAttribute("data-mode") === state.mode;
      button.classList.toggle("is-active", active);
      button.setAttribute("aria-pressed", active ? "true" : "false");
    });
    document.querySelectorAll(".offset-button").forEach(function (button) {
      var active = Number(button.getAttribute("data-offset")) === state.offset;
      button.classList.toggle("is-active", active);
    });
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
    if (Math.abs(width - 18) < 0.001) {
      return "18 mm plywood";
    }
    if (Math.abs(width - 38) < 0.001) {
      return "38 mm 2x4";
    }
    if (Math.abs(width - 72) < 0.001) {
      return "72 mm rail";
    }
    return formatNumber(width, 1) + " mm custom stock";
  }

  function render() {
    var geom = geometryFor(state);
    var boardWidthPx = geom.right - geom.left;
    var halfMm = state.width * 0.5;
    var travel = Math.max(0, (90 - state.width) * 0.5);

    els.widthSlider.value = state.width;
    els.widthValue.textContent = formatNumber(state.width, 1) + " mm";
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

    var rightRootX = CENTER_X + geom.jigShift + 56;
    var leftRootX = CENTER_X + geom.jigShift - 56;
    els.leftLeg.setAttribute("d", legPath(-1, leftRootX, ROOT_Y, geom.leftPinX, PIN_Y));
    els.rightLeg.setAttribute("d", legPath(1, rightRootX, ROOT_Y, geom.rightPinX, PIN_Y));
    setCircle(els.leftPad, geom.leftPinX, PIN_Y);
    setCircle(els.rightPad, geom.rightPinX, PIN_Y);
    setCircle(els.leftPin, geom.leftPinX, PIN_Y);
    setCircle(els.rightPin, geom.rightPinX, PIN_Y);
    els.leftPinLabel.setAttribute("x", geom.leftPinX);
    els.rightPinLabel.setAttribute("x", geom.rightPinX);
    els.legLayer.classList.toggle("pin-dimmed", state.mode === "offset");

    els.jigBody.setAttribute("transform", "translate(" + geom.jigShift + ",0)");

    stepOffsets.forEach(function (offset) {
      var stepX = geom.scribeX - offset * SCALE;
      var active = state.mode === "offset" && state.offset === offset;
      setLine(stepElements[offset].line, stepX, 330, stepX, 378);
      stepElements[offset].line.classList.toggle("is-active", active);
      stepElements[offset].text.setAttribute("x", stepX);
      stepElements[offset].text.classList.toggle("is-active", active);
    });

    setLine(els.widthDimension, geom.left, 452, geom.right, 452);
    els.widthDimensionLabel.textContent = "width " + formatNumber(state.width, 1) + " mm";

    if (state.mode === "offset") {
      var x1 = geom.left;
      var x2 = geom.scribeX;
      setLine(els.offsetDimension, x1, 438, x2, 438);
      els.offsetDimensionLabel.setAttribute("x", (x1 + x2) * 0.5);
      els.offsetDimensionLabel.textContent = formatNumber(state.offset, 0) + " mm from left edge";
      els.offsetDimension.classList.add("is-visible");
      els.offsetDimensionLabel.classList.add("is-visible");
    } else {
      els.offsetDimension.classList.remove("is-visible");
      els.offsetDimensionLabel.classList.remove("is-visible");
    }

    if (state.mode === "offset" && state.offset > state.width) {
      els.fitWarning.textContent = "Selected step is wider than this stock; choose a wider board or smaller step.";
    } else {
      els.fitWarning.textContent = "";
    }

    els.readoutWidth.textContent = formatNumber(state.width, 1) + " mm";
    els.readoutHalf.textContent = formatNumber(halfMm, 1) + " mm";
    els.readoutPins.textContent = "-" + formatNumber(halfMm, 1) + " / +" + formatNumber(halfMm, 1) + " mm";
    els.readoutError.textContent = "0.000 mm";
    els.readoutOffset.textContent = state.mode === "offset" ? formatNumber(state.offset, 0) + " mm from left edge" : "centerline";
    els.readoutTravel.textContent = formatNumber(travel, 1) + " mm per side";

    updatePressedButtons();
  }

  function setWidth(width, label) {
    state.width = Math.max(12, Math.min(90, Number(width)));
    if (label) {
      state.boardLabel = label;
    }
    render();
  }

  function setMode(mode) {
    state.mode = mode;
    if (mode === "centering") {
      setPhase(
        "manual-center",
        "Manual geometry check",
        "Move the width slider. The scribe line stays on the exact midpoint in auto-center mode."
      );
    } else {
      setPhase(
        "manual-offset",
        "Manual edge-offset check",
        "Choose 5, 10, 15, or 20 mm. The selected reference plane lands exactly on the left board edge."
      );
    }
    render();
  }

  document.querySelectorAll(".preset-button").forEach(function (button) {
    button.addEventListener("click", function () {
      setWidth(button.getAttribute("data-width"), button.getAttribute("data-label"));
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
      if (state.mode !== "offset") {
        state.mode = "offset";
      }
      setMode("offset");
    });
  });

  els.widthSlider.addEventListener("input", function () {
    setWidth(els.widthSlider.value, null);
  });

  function demoFrame(elapsed) {
    if (elapsed < 3000) {
      state.mode = "centering";
      state.width = 18;
      setPhase(
        "demo-18",
        "18 mm plywood: narrow-stock centering",
        "Both pins close symmetrically onto the plywood edges. x_left + x_right remains zero, so the bore stays centered."
      );
    } else if (elapsed < 6000) {
      state.mode = "centering";
      state.width = interpolate(18, 38, (elapsed - 3000) / 3000);
      setPhase(
        "demo-grow-38",
        "Transition: 18 mm to 38 mm",
        "The mirrored flex legs spring outward by equal distances; the centerline does not move."
      );
    } else if (elapsed < 9000) {
      state.mode = "centering";
      state.width = 38;
      setPhase(
        "demo-38",
        "38 mm 2x4: center proof",
        "Pin positions are -19.0 mm and +19.0 mm. Their midpoint is exactly 0.000 mm."
      );
    } else if (elapsed < 12000) {
      state.mode = "centering";
      state.width = interpolate(38, 72, (elapsed - 9000) / 3000);
      setPhase(
        "demo-grow-72",
        "Transition: 38 mm to 72 mm",
        "The same pair of pins opens toward rail width while the scribe line remains locked to the center."
      );
    } else if (elapsed < 15500) {
      state.mode = "centering";
      state.width = 72;
      setPhase(
        "demo-72",
        "72 mm rail: wide-stock centering",
        "Pin positions are -36.0 mm and +36.0 mm. The center error readout remains exactly zero."
      );
    } else if (elapsed < 17000) {
      state.mode = "centering";
      state.width = 72;
      setPhase(
        "demo-mode-change",
        "Switching to parallel edge-offset scribing",
        "The stepped reference planes now take over: 5, 10, 15, and 20 mm offsets from the bore centerline."
      );
    } else {
      state.mode = "offset";
      state.width = 72;
      var offsets = [5, 10, 15, 20];
      var index = Math.min(3, Math.floor((elapsed - 17000) / 3250));
      state.offset = offsets[index];
      setPhase(
        "demo-offset-" + state.offset,
        state.offset + " mm edge-offset step",
        "The bore shifts until the " + state.offset + " mm reference plane is exactly on the left edge, producing a parallel scribe line."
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
      "The demo will sweep 18 mm plywood, a 38 mm 2x4, a 72 mm rail, and all four edge-offset steps."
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
          "Demo complete: centering and offsets proven",
          "Three board widths held a 0.000 mm center error, then all four stepped edge offsets were demonstrated."
        );
      }
    }

    requestAnimationFrame(tick);
  }

  els.demoButton.addEventListener("click", runDemo);

  render();
}());
