#pragma once

// Self-contained status page for the round-display combo-board unit.
// Same AP+JSON-polling pattern as the other UM982 units; no battery
// section since this build has no battery monitor.
//
// Matches the .ino's current (pre-HEADING_OFFSET_DEG) handleData() JSON
// fields exactly - dropped the "Offset applied" row that an earlier
// version of this file had, since this .ino doesn't send headingOffsetDeg
// (it would have shown as a dead field / silently broken the poll loop).

const char WEBPAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>GNSS Heading (Round)</title>
<style>
  body { background:#111; color:#eee; font-family: sans-serif; text-align:center; margin:0; padding:20px; }
  h1 { font-size:1.1em; color:#9cf; margin-bottom: 0.5em; }
  .big { font-size:3em; font-weight:bold; margin:0.2em 0; }
  .row { display:flex; justify-content:center; gap:2em; flex-wrap:wrap; margin:0.6em 0; }
  .label { font-size:0.8em; color:#999; }
  .val { font-size:1.3em; }
  .bad { color:#f66; }
  .ok { color:#6f6; }
  .warn { color:#fc6; }
</style>
</head>
<body>
  <h1>GNSS Heading &mdash; Round Display</h1>
  <div class="big" id="heading">---.-&deg;</div>
  <div id="compass" class="val">--</div>

  <div class="row">
    <div><div class="label">Heading mode</div><div class="val" id="headingMode">--</div></div>
    <div><div class="label">SVs used (hdg)</div><div class="val" id="svUsed">--</div></div>
    <div><div class="label">Baseline (m)</div><div class="val" id="baselineM">--</div></div>
    <div><div class="label">Pitch (deg)</div><div class="val" id="pitchDeg">--</div></div>
  </div>

  <div class="row">
    <div><div class="label">Fix</div><div class="val" id="fixQuality">--</div></div>
    <div><div class="label">Sats (pos)</div><div class="val" id="numSV">--</div></div>
    <div><div class="label">Grid locator</div><div class="val" id="grid">--------</div></div>
  </div>

  <div class="row">
    <div><div class="label">Latitude</div><div class="val" id="lat">--</div></div>
    <div><div class="label">Longitude</div><div class="val" id="lon">--</div></div>
  </div>

<script>
async function poll() {
  try {
    const r = await fetch('/data');
    const d = await r.json();

    const h = document.getElementById('heading');
    h.textContent = (d.headingValid ? d.headingDeg.toFixed(1) : '---.-') + '°';
    h.className = 'big ' + (d.headingValid ? 'ok' : 'bad');

    document.getElementById('compass').textContent = d.compass || '--';
    document.getElementById('headingMode').textContent = d.headingMode || '--';
    document.getElementById('svUsed').textContent = d.svUsed;
    document.getElementById('baselineM').textContent = d.baselineM.toFixed(3);
    document.getElementById('pitchDeg').textContent = d.pitchDeg.toFixed(1);

    const fq = document.getElementById('fixQuality');
    fq.textContent = d.fixQuality;
    fq.className = 'val ' + (d.posValid ? 'ok' : 'warn');

    document.getElementById('numSV').textContent = d.numSV;
    document.getElementById('grid').textContent = d.grid || '--------';
    document.getElementById('lat').textContent = d.posValid ? d.lat.toFixed(6) : '--';
    document.getElementById('lon').textContent = d.posValid ? d.lon.toFixed(6) : '--';
  } catch (e) {
    // ignore transient fetch errors between polls
  }
}
setInterval(poll, 1000);
poll();
</script>
</body>
</html>
)rawliteral";
