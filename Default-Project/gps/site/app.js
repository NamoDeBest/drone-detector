(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const fmt = (value, digits = 0) =>
    value === null || value === undefined || Number.isNaN(Number(value))
      ? "—"
      : Number(value).toFixed(digits);

  const els = {
    chipLink: $("chipLink"),
    chipFix: $("chipFix"),
    chipDemo: $("chipDemo"),
    verdict: $("verdict"),
    verdictGlyph: $("verdictGlyph"),
    verdictTitle: $("verdictTitle"),
    verdictText: $("verdictText"),
    verdictNote: $("verdictNote"),
    statAge: $("statAge"),
    statRate: $("statRate"),
    statChecksum: $("statChecksum"),
    checkLink: $("checkLink"),
    checkLinkValue: $("checkLinkValue"),
    checkData: $("checkData"),
    checkDataValue: $("checkDataValue"),
    checkValid: $("checkValid"),
    checkValidValue: $("checkValidValue"),
    checkFix: $("checkFix"),
    checkFixValue: $("checkFixValue"),
    fixBadge: $("fixBadge"),
    noFix: $("noFix"),
    noFixTitle: $("noFixTitle"),
    noFixText: $("noFixText"),
    fixData: $("fixData"),
    latValue: $("latValue"),
    lonValue: $("lonValue"),
    altValue: $("altValue"),
    speedValue: $("speedValue"),
    courseValue: $("courseValue"),
    posMeta: $("posMeta"),
    mapLink: $("mapLink"),
    skyTitle: $("skyTitle"),
    satUsedValue: $("satUsedValue"),
    satViewValue: $("satViewValue"),
    skySats: $("skySats"),
    skyEmpty: $("skyEmpty"),
    satBars: $("satBars"),
    utcValue: $("utcValue"),
    dateValue: $("dateValue"),
    qualityValue: $("qualityValue"),
    hdopValue: $("hdopValue"),
    talkersValue: $("talkersValue"),
    clockState: $("clockState"),
    diagList: $("diagList"),
    boardLogWrap: $("boardLogWrap"),
    boardLog: $("boardLog"),
    rawPanel: $("rawPanel"),
    rawSummary: $("rawSummary"),
    rawStatus: $("rawStatus"),
    rawLog: $("rawLog"),
    pauseLog: $("pauseLog"),
    follow: $("follow"),
    mapEmpty: $("mapEmpty"),
    footerPort: $("footerPort"),
  };

  let latest = null;
  let serverLost = false;
  let paused = false;
  let map = null;
  let marker = null;
  let trailLine = null;
  let mapReady = false;
  let mapHasFix = false;

  // ------------------------------------------------------------------ map

  function initMap() {
    if (typeof L === "undefined") {
      els.mapEmpty.textContent = "Map library unavailable — GPS data still works.";
      return;
    }
    map = L.map("map", {
      zoomControl: true,
      worldCopyJump: true,
      attributionControl: true,
    }).setView([20, 0], 2);

    L.tileLayer(
      "https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Dark_Gray_Base/MapServer/tile/{z}/{y}/{x}",
      {
        maxZoom: 19,
        maxNativeZoom: 16,
        attribution: "Tiles &copy; Esri &mdash; Esri, HERE, Garmin, &copy; OpenStreetMap contributors",
      }
    ).addTo(map);

    L.tileLayer(
      "https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Dark_Gray_Reference/MapServer/tile/{z}/{y}/{x}",
      { maxZoom: 19, maxNativeZoom: 16 }
    ).addTo(map);

    trailLine = L.polyline([], {
      color: "#3ddc97",
      weight: 3,
      opacity: 0.55,
      lineJoin: "round",
    }).addTo(map);

    marker = L.circleMarker([0, 0], {
      radius: 7,
      color: "#3ddc97",
      weight: 2,
      fillColor: "#3ddc97",
      fillOpacity: 0.9,
      className: "gps-marker",
    }).addTo(map);
    marker.setStyle({ opacity: 0, fillOpacity: 0 });

    mapReady = true;
    window.setTimeout(() => map.invalidateSize(), 250);
  }

  function updateMap(data) {
    if (!mapReady) return;
    const hasFix = Boolean(
      data.fix && data.lat !== null && data.lon !== null
    );

    els.mapEmpty.hidden = hasFix;

    if (!hasFix) {
      mapHasFix = false;
      marker.setStyle({ opacity: 0, fillOpacity: 0 });
      if (serverLost) {
        els.mapEmpty.textContent = "Dashboard server offline.";
      } else if (data.age_s !== null) {
        els.mapEmpty.textContent = data.valid
          ? "NMEA is live — waiting for a satellite fix…"
          : "Waiting for a valid position…";
      } else {
        els.mapEmpty.textContent = "Waiting for a position fix…";
      }
      return;
    }

    const pos = [data.lat, data.lon];
    marker.setLatLng(pos);
    marker.setStyle({ opacity: 1, fillOpacity: 0.9 });
    trailLine.setLatLngs(data.trail && data.trail.length ? data.trail : [pos]);

    if (!mapHasFix) {
      map.setView(pos, 16);
      mapHasFix = true;
    } else if (els.follow.checked) {
      const distance = map.distance(map.getCenter(), pos);
      if (distance > 8) map.panTo(pos, { animate: true, duration: 0.5 });
    }
  }

  // --------------------------------------------------------------- helpers

  function setChip(element, text, tone) {
    element.querySelector(".chip-text").textContent = text;
    element.className = "chip" + (tone ? " is-" + tone : "");
  }

  function setCheck(element, valueElement, state, value) {
    element.dataset.state = state;
    element.querySelector(".check-icon").textContent =
      state === "pass" ? "✓" : state === "warn" ? "!" : state === "fail" ? "×" : "·";
    valueElement.textContent = value;
    valueElement.title = value;
  }

  function fixLabel(data) {
    if (!data.fix) return "NO FIX";
    if (data.fix_type === 2) return "2D FIX";
    if (data.fix_type === 3) return "3D FIX";
    if (data.quality === 2) return "DGPS FIX";
    return "FIX";
  }

  function qualityLabel(value) {
    const labels = {
      0: "none",
      1: "GPS",
      2: "DGPS",
      3: "PPS",
      4: "RTK",
      5: "Float RTK",
      6: "estimated",
      8: "manual",
    };
    return labels[value] || (value ? "Q" + value : "—");
  }

  function ageLabel(seconds) {
    if (seconds === null || seconds === undefined) return "—";
    if (seconds < 1) return "now";
    if (seconds < 10) return seconds.toFixed(1) + " s";
    if (seconds < 90) return Math.round(seconds) + " s";
    return Math.floor(seconds / 60) + " min";
  }

  function shortPort(data) {
    if (data.demo) return "demo mode";
    if (!data.port) return "auto-detect";
    return String(data.port).replace("/dev/cu.", "");
  }

  function satellitePrefix(system) {
    return (
      {
        GPS: "G",
        GLONASS: "R",
        Galileo: "E",
        BeiDou: "C",
        GNSS: "G",
        QZSS: "J",
      }[system] || "S"
    );
  }

  function svgNode(name, attrs = {}) {
    const node = document.createElementNS("http://www.w3.org/2000/svg", name);
    for (const [key, value] of Object.entries(attrs)) {
      node.setAttribute(key, value);
    }
    return node;
  }

  function snrClass(snr) {
    if (snr === null || snr === undefined) return "snr-weak";
    if (snr >= 35) return "snr-good";
    if (snr >= 24) return "snr-ok";
    return "snr-weak";
  }

  // --------------------------------------------------------------- verdict

  function verdictFor(data) {
    if (serverLost) {
      return {
        tone: "fail",
        glyph: "×",
        title: "Dashboard server lost",
        text: "The page cannot reach the local GPS service.",
        note: "Restart it with: cd gps && ./start_web.sh",
      };
    }

    if (!data.connected) {
      if (data.holder) {
        return {
          tone: "fail",
          glyph: "×",
          title: "Serial port is busy",
          text: data.error || "Another application has the USB serial port open.",
          note: "Close the other GPS tab or serial monitor. This page reconnects by itself.",
        };
      }
      return {
        tone: "fail",
        glyph: "×",
        title: "No board on USB",
        text: data.error || "The Pico's USB serial port was not found.",
        note: "Plug the Pico into USB. It should appear as /dev/cu.usbmodem*.",
      };
    }

    if (data.age_s === null) {
      const boardLines = data.boot_log || [];
      const boardMessage = boardLines.slice(-1)[0];
      const bootText = boardLines.join(" ");
      let note = boardMessage
        ? "Board says: " + boardMessage
        : "Check red VCC → 3V3, grey GND → GND, and yellow GPS TX → GP5.";
      if (/wiznet6k|network\.|ethernet/i.test(bootText)) {
        note =
          "The Pico is running other MicroPython/network code. Install pico_main.py with ./deploy.sh, then reset.";
      } else if (/micropython/i.test(bootText)) {
        note = "The Pico is at its MicroPython prompt. Install pico_main.py with ./deploy.sh.";
      }
      return {
        tone: "fail",
        glyph: "!",
        title: "Board connected — no GPS data",
        text: "The USB serial port is open, but no NMEA sentences have arrived.",
        note,
      };
    }

    if (data.age_s > 5) {
      return {
        tone: "fail",
        glyph: "!",
        title: "GPS data stopped",
        text: "The last valid NMEA sentence was " + ageLabel(data.age_s) + " ago.",
        note: "Check that the Pico is still connected and the GPS still has power.",
      };
    }

    if (!data.valid) {
      return {
        tone: "fail",
        glyph: "×",
        title: "NMEA checksums are failing",
        text: "Data is arriving, but none of it has a valid NMEA checksum.",
        note: "Check the common ground and that the GPS is running at 9600 baud.",
      };
    }

    if (data.bad > 0) {
      const total = data.valid + data.bad;
      if (data.bad / total > 0.15) {
        return {
          tone: "warn",
          glyph: "!",
          title: "Serial data is noisy",
          text: data.bad + " of " + total + " sentences failed their checksum.",
          note: "Check the ground connection and keep the GPS wires short.",
        };
      }
    }

    if (data.fix) {
      return {
        tone: "pass",
        glyph: "✓",
        title: "GPS is working",
        text:
          fixLabel(data) +
          " · " +
          (data.sats_used || 0) +
          " satellites used" +
          (data.hdop !== null ? " · HDOP " + fmt(data.hdop, 1) : "") +
          ".",
        note: "NMEA checksums are valid and the position update is live.",
      };
    }

    const inView = data.sats_view || (data.satellites || []).length;
    return {
      tone: "warn",
      glyph: "!",
      title: "GPS is alive — no fix yet",
      text:
        "Valid NMEA is arriving at " +
        fmt(data.rate, 1) +
        " sentences/s" +
        (inView ? ", with " + inView + " satellite" + (inView === 1 ? "" : "s") + " in view" : "") +
        ".",
      note: "Power and UART are good. A fix needs a clear sky view; a cold start can take 1–5 minutes.",
    };
  }

  function renderVerdict(data, result) {
    els.verdict.className = "verdict is-" + result.tone;
    els.verdictGlyph.textContent = result.glyph;
    els.verdictTitle.textContent = result.title;
    els.verdictText.textContent = result.text;
    if (result.note) {
      els.verdictNote.hidden = false;
      els.verdictNote.textContent = result.note;
    } else {
      els.verdictNote.hidden = true;
    }

    setChip(
      els.chipLink,
      "USB",
      data.connected ? "green" : "red"
    );
    els.chipLink.title = data.port || data.error || "No serial port";

    const fixing = Boolean(data.fix);
    setChip(els.chipFix, fixLabel(data), fixing ? "green" : data.valid ? "amber" : "red");
    els.chipDemo.hidden = !data.demo;

    els.statAge.textContent =
      data.age_s === null ? "—" : ageLabel(data.age_s);
    els.statRate.textContent = data.age_s === null ? "—" : fmt(data.rate, 1) + " /s";
    const total = data.valid + data.bad;
    els.statChecksum.textContent =
      total === 0 ? "—" : Math.round((data.valid / total) * 100) + "%";
    els.statChecksum.title = data.valid + " valid of " + total;
  }

  // ----------------------------------------------------------- checklist UI

  function renderChecks(data) {
    if (serverLost) {
      setCheck(els.checkLink, els.checkLinkValue, "fail", "server lost");
      setCheck(els.checkData, els.checkDataValue, "fail", "server lost");
      setCheck(els.checkValid, els.checkValidValue, "fail", "server lost");
      setCheck(els.checkFix, els.checkFixValue, "fail", "server lost");
      return;
    }

    setCheck(
      els.checkLink,
      els.checkLinkValue,
      data.connected ? "pass" : "fail",
      data.connected ? shortPort(data) : data.holder ? data.holder + " busy" : "not found"
    );

    if (data.age_s !== null && data.age_s <= 5) {
      setCheck(
        els.checkData,
        els.checkDataValue,
        "pass",
        fmt(data.rate, 1) + "/s · " + ageLabel(data.age_s)
      );
    } else {
      setCheck(
        els.checkData,
        els.checkDataValue,
        "fail",
        data.age_s === null ? "no NMEA" : "stopped " + ageLabel(data.age_s)
      );
    }

    if (data.valid > 0 && data.bad === 0) {
      setCheck(els.checkValid, els.checkValidValue, "pass", data.valid + " valid");
    } else if (data.valid > 0) {
      setCheck(els.checkValid, els.checkValidValue, "warn", data.bad + " bad");
    } else if (data.bad > 0) {
      setCheck(els.checkValid, els.checkValidValue, "fail", "checksum fail");
    } else {
      setCheck(els.checkValid, els.checkValidValue, "idle", "waiting");
    }

    if (data.fix) {
      setCheck(els.checkFix, els.checkFixValue, "pass", fixLabel(data));
    } else if (data.valid > 0) {
      setCheck(els.checkFix, els.checkFixValue, "warn", "no fix yet");
    } else {
      setCheck(els.checkFix, els.checkFixValue, "fail", "no data");
    }
  }

  // ------------------------------------------------------------- position UI

  function renderPosition(data) {
    const hasFix = Boolean(data.fix && data.lat !== null && data.lon !== null);
    els.fixBadge.textContent = fixLabel(data);
    els.fixBadge.className = "badge" + (hasFix ? " is-green" : data.valid ? " is-amber" : "");

    els.noFix.hidden = hasFix;
    els.fixData.hidden = !hasFix;

    if (hasFix) {
      els.latValue.textContent = fmt(data.lat, 6);
      els.lonValue.textContent = fmt(data.lon, 6);
      els.altValue.textContent = fmt(data.alt, 1);
      els.speedValue.textContent = fmt(data.speed_kmh, 1);
      els.courseValue.textContent = fmt(data.course, 0);
      els.mapLink.hidden = false;
      els.mapLink.href =
        "https://www.openstreetmap.org/?mlat=" +
        data.lat +
        "&mlon=" +
        data.lon +
        "#map=17/" +
        data.lat +
        "/" +
        data.lon;
      els.posMeta.textContent =
        "quality " +
        data.quality +
        " · " +
        data.sats_used +
        " sats used" +
        (data.hdop !== null ? " · HDOP " + fmt(data.hdop, 1) : "");
    } else {
      els.mapLink.hidden = true;
      if (serverLost) {
        els.noFixTitle.textContent = "Dashboard offline";
        els.noFixText.textContent =
          "Restart the local GPS service, then this page reconnects automatically.";
      } else if (data.age_s === null) {
        els.noFixTitle.textContent = data.connected
          ? "Waiting for NMEA"
          : "Waiting for the board";
        els.noFixText.textContent = data.connected
          ? "The USB link is open. The GPS has not sent a sentence yet."
          : "Plug in the Pico and give the GPS a clear view of the sky.";
      } else if (data.age_s > 5) {
        els.noFixTitle.textContent = "No live GPS data";
        els.noFixText.textContent = "The last sentence arrived " + ageLabel(data.age_s) + " ago.";
      } else {
        els.noFixTitle.textContent = "Searching for satellites";
        const inView = data.sats_view || 0;
        els.noFixText.textContent = inView
          ? inView +
            " satellite" +
            (inView === 1 ? "" : "s") +
            " in view. A position fix needs at least 4; a clear sky view helps."
          : "Valid NMEA is arriving. Move the antenna outdoors and wait for a fix.";
      }
      els.posMeta.textContent =
        data.age_s !== null && data.age_s <= 5
          ? "NMEA live · position not fixed"
          : "Waiting for NMEA…";
    }
  }

  // ------------------------------------------------------------- satellite UI

  function renderSatellites(data) {
    const satellites = data.satellites || [];
    const used = satellites.filter((sat) => sat.used);
    const inView = data.sats_view || satellites.length;

    els.satUsedValue.textContent = data.sats_used || 0;
    els.satViewValue.textContent = inView;

    if (serverLost) {
      els.skyTitle.textContent = "Dashboard offline";
      els.skyEmpty.textContent = "Restart the local GPS service to see satellite data.";
    } else if (data.age_s === null) {
      els.skyTitle.textContent = "No satellites yet";
      els.skyEmpty.textContent = "Waiting for GSV satellite details…";
    } else if (!satellites.length) {
      els.skyTitle.textContent = "No satellite details";
      els.skyEmpty.textContent = "The receiver has not reported GSV data yet.";
    } else {
      els.skyTitle.textContent = inView + " in view · " + used.length + " used";
      els.skyEmpty.textContent = "";
    }

    els.skyEmpty.hidden = satellites.length > 0;
    els.skySats.replaceChildren();

    const cx = 160;
    const cy = 160;
    const radius = 142;

    for (const sat of satellites) {
      if (!Number.isFinite(sat.elev) || !Number.isFinite(sat.azim)) continue;
      const elevation = Math.max(0, Math.min(90, sat.elev));
      const azimuth = ((sat.azim % 360) + 360) % 360;
      const rho = radius * (1 - elevation / 90);
      const x = cx + rho * Math.sin((azimuth * Math.PI) / 180);
      const y = cy - rho * Math.cos((azimuth * Math.PI) / 180);

      const group = svgNode("g");
      const title = svgNode("title");
      title.textContent =
        satellitePrefix(sat.system) +
        String(sat.prn).padStart(2, "0") +
        " · " +
        (sat.system || "GNSS") +
        " · elev " +
        fmt(sat.elev, 0) +
        "° · az " +
        fmt(sat.azim, 0) +
        "° · SNR " +
        (sat.snr === null || sat.snr === undefined ? "—" : sat.snr);
      group.appendChild(title);

      const dot = svgNode("circle", {
        cx: x,
        cy: y,
        r: sat.used ? 5.2 : 4.2,
        class: "sat-dot " + snrClass(sat.snr) + (sat.used ? " used" : ""),
      });
      group.appendChild(dot);

      const label = svgNode("text", {
        x,
        y: y - 9,
        class: "sat-label" + (sat.used ? " used" : ""),
      });
      label.textContent = String(sat.prn).padStart(2, "0");
      group.appendChild(label);
      els.skySats.appendChild(group);
    }

    const withSnr = satellites
      .filter((sat) => sat.snr !== null && sat.snr !== undefined)
      .sort((a, b) => b.snr - a.snr)
      .slice(0, 7);

    els.satBars.replaceChildren();
    if (!withSnr.length) {
      const line = document.createElement("p");
      line.className = "muted-line";
      line.textContent = satellites.length
        ? "No signal levels reported yet."
        : "GSV satellite signal levels will appear here.";
      els.satBars.appendChild(line);
      return;
    }

    for (const sat of withSnr) {
      const row = document.createElement("div");
      row.className = "sat-bar";

      const id = document.createElement("span");
      id.className = "id" + (sat.used ? " used" : "");
      id.textContent =
        satellitePrefix(sat.system) + String(sat.prn).padStart(2, "0");

      const bar = document.createElement("span");
      bar.className = "bar";
      const fill = document.createElement("i");
      const strength = snrClass(sat.snr).replace("snr-", "");
      fill.className = strength;
      fill.style.width = Math.max(3, Math.min(100, (sat.snr / 50) * 100)) + "%";
      bar.appendChild(fill);

      const snr = document.createElement("span");
      snr.className = "snr";
      snr.textContent = sat.snr;

      row.append(id, bar, snr);
      els.satBars.appendChild(row);
    }
  }

  // ----------------------------------------------------------------- clock

  function renderClock(data) {
    els.utcValue.textContent = data.utc || "--:--:--";
    els.dateValue.textContent = data.date || "—";
    els.qualityValue.textContent = qualityLabel(data.quality);
    els.hdopValue.textContent = fmt(data.hdop, 1);
    els.talkersValue.textContent = (data.talkers || []).join(" ") || "—";

    let state = "waiting";
    let tone = "";
    if (serverLost) {
      state = "offline";
    } else if (data.connected) {
      if (data.age_s !== null && data.age_s <= 5) {
        state = "live";
        tone = "is-green";
      } else if (data.age_s !== null) {
        state = "stale";
        tone = "is-amber";
      } else {
        state = "waiting";
      }
    }
    els.clockState.textContent = state;
    els.clockState.className = "mini-state " + tone;
  }

  // ------------------------------------------------------------ diagnostics

  function addDiag(state, title, text) {
    const item = document.createElement("div");
    item.className = "diag-item " + state;
    const dot = document.createElement("span");
    dot.className = "diag-dot";
    const copy = document.createElement("div");
    const heading = document.createElement("strong");
    heading.textContent = title;
    const paragraph = document.createElement("p");
    paragraph.textContent = text;
    copy.append(heading, paragraph);
    item.append(dot, copy);
    els.diagList.appendChild(item);
  }

  function renderDiagnostics(data) {
    els.diagList.replaceChildren();

    if (serverLost) {
      addDiag(
        "bad",
        "Dashboard service unreachable",
        "Restart with ./start_web.sh, then reload this page."
      );
      return;
    }

    if (data.connected) {
      addDiag(
        "ok",
        "USB serial link open",
        (data.port || "serial") +
          (data.baud ? " · " + data.baud + " baud" : "") +
          (data.demo ? " · simulated data" : "")
      );
    } else {
      addDiag(
        "bad",
        "USB serial link not available",
        data.error || "Connect the Pico and try again."
      );
    }

    if (data.age_s !== null && data.age_s <= 5) {
      addDiag(
        "ok",
        "NMEA stream is alive",
        fmt(data.rate, 1) +
          " sentences/s · last one " +
          ageLabel(data.age_s) +
          " ago · " +
          (data.types && Object.keys(data.types).length
            ? Object.keys(data.types).sort().join(" ")
            : "NMEA 0183")
      );
    } else if (data.connected) {
      const bootText = (data.boot_log || []).join(" ");
      const runningOtherCode = /wiznet6k|network\.|ethernet/i.test(bootText);
      addDiag(
        "bad",
        "No NMEA from the GPS",
        runningOtherCode
          ? "The Pico is running other MicroPython/network code, not the GPS bridge. Install pico_main.py with ./deploy.sh and reset the board."
          : "USB is working, but UART1 is silent. Check red VCC → 3V3, grey GND → GND, and yellow GPS TX → GP5."
      );
    } else {
      addDiag(
        "bad",
        "No GPS data",
        "Waiting for the Pico to appear on USB."
      );
    }

    if (data.valid > 0 && data.bad === 0) {
      addDiag(
        "ok",
        "Checksums are clean",
        data.valid +
          " valid sentence" +
          (data.valid === 1 ? "" : "s") +
          " received" +
          (data.talkers && data.talkers.length
            ? " · talkers " + data.talkers.join(" ")
            : "") +
          "."
      );
    } else if (data.bad > 0) {
      addDiag(
        "warn",
        "Checksum errors detected",
        data.bad +
          " sentence" +
          (data.bad === 1 ? "" : "s") +
          " failed validation. Check ground and the 9600-baud setting."
      );
    } else {
      addDiag(
        "bad",
        "No sentences to validate",
        "Once NMEA arrives, each sentence is checked with its XOR checksum."
      );
    }

    if (data.fix) {
      addDiag(
        "ok",
        fixLabel(data) + " acquired",
        (data.sats_used || 0) +
          " satellites used" +
          (data.hdop !== null ? " · HDOP " + fmt(data.hdop, 1) : "") +
          " · " +
          (data.alt !== null ? fmt(data.alt, 1) + " m MSL" : "altitude pending") +
          "."
      );
    } else if (data.valid > 0) {
      addDiag(
        "warn",
        "No position fix yet",
        "This is normal indoors or during a cold start. Put the antenna outside with a clear sky view and wait 1–5 minutes."
      );
    } else {
      addDiag(
        "bad",
        "Fix not available",
        "A fix needs valid NMEA from at least 4 satellites."
      );
    }

    const boardLines = (data.boot_log || []).slice(-3);
    if (boardLines.length) {
      els.boardLogWrap.hidden = false;
      els.boardLog.textContent = boardLines.join("\n");
    } else {
      els.boardLogWrap.hidden = true;
      els.boardLog.textContent = "";
    }
  }

  // ------------------------------------------------------------------- raw

  function renderRaw(data, force = false) {
    if (paused && !force) return;
    const log = data.log || [];
    const pre = els.rawLog;
    const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 32;
    pre.textContent = log.length
      ? log.join("\n")
      : "Waiting for NMEA sentences…";
    if (els.rawPanel.open && (atBottom || force)) pre.scrollTop = pre.scrollHeight;

    els.rawSummary.textContent =
      data.sentences +
      " sentence" +
      (data.sentences === 1 ? "" : "s") +
      " · " +
      data.valid +
      " valid";
    const lastSeen =
      data.age_s === null
        ? null
        : data.age_s < 1
          ? "just now"
          : ageLabel(data.age_s) + " ago";
    els.rawStatus.textContent = paused
      ? "Paused"
      : serverLost
        ? "Server offline"
        : lastSeen
          ? "Auto-scrolling · last NMEA " + lastSeen
          : "Waiting for data…";
  }

  // ---------------------------------------------------------------- render

  function render(data) {
    renderVerdict(data, verdictFor(data));
    renderChecks(data);
    renderPosition(data);
    renderSatellites(data);
    renderClock(data);
    renderDiagnostics(data);
    renderRaw(data);
    updateMap(data);

    els.footerPort.textContent = data.demo
      ? "serial: demo"
      : data.port
        ? "serial: " + data.port
        : "serial: auto-detect";
  }

  function blankState(error) {
    return {
      connected: false,
      port: null,
      port_label: null,
      error: String(error || "Dashboard service unreachable"),
      holder: null,
      baud: null,
      demo: false,
      age_s: null,
      serial_age_s: null,
      rate: 0,
      sentences: 0,
      valid: 0,
      bad: 0,
      talkers: [],
      types: {},
      fix: false,
      fix_type: 0,
      quality: 0,
      lat: null,
      lon: null,
      alt: null,
      geoid: null,
      sats_used: 0,
      sats_view: 0,
      hdop: null,
      pdop: null,
      vdop: null,
      speed_kmh: null,
      speed_knots: null,
      course: null,
      utc: null,
      date: null,
      satellites: [],
      trail: [],
      log: [],
      boot_log: [],
      updated_at: Date.now() / 1000,
    };
  }

  function renderServerLost(error) {
    latest = null;
    render(blankState(error));
    setChip(els.chipLink, "OFFLINE", "red");
    setChip(els.chipFix, "NO DATA", "red");
    els.chipLink.title = String(error || "");
    if (mapReady) {
      els.mapEmpty.hidden = false;
      els.mapEmpty.textContent = "Dashboard server offline.";
    }
  }

  // ------------------------------------------------------------------- loop

  async function tick() {
    try {
      const response = await fetch("/api/gps", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      latest = data;
      serverLost = false;
      render(data);
    } catch (error) {
      serverLost = true;
      renderServerLost(error);
    }
  }

  // ------------------------------------------------------------------ events

  els.pauseLog.addEventListener("click", () => {
    paused = !paused;
    els.pauseLog.textContent = paused ? "Resume" : "Pause";
    els.pauseLog.classList.toggle("is-on", paused);
    if (paused) {
      els.rawStatus.textContent = "Paused";
    } else if (latest) {
      renderRaw(latest, true);
    }
  });

  els.rawPanel.addEventListener("toggle", () => {
    if (els.rawPanel.open) {
      els.rawLog.scrollTop = els.rawLog.scrollHeight;
    }
  });

  els.follow.addEventListener("change", () => {
    if (map && els.follow.checked && latest && latest.fix) {
      map.setView([latest.lat, latest.lon], Math.max(map.getZoom(), 15));
    }
  });

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) tick();
  });

  initMap();
  tick();
  window.setInterval(tick, 1000);
})();
