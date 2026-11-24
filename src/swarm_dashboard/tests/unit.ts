// AC2 unit evidence: badges computed from Meta ages (and rendered into card HTML). Prints "ok:"/"FAIL:" lines.
import { badgeFor, s2t, STALE_MEAS_AGE_S, UNKNOWN_AGE_S } from "../src/staleness";
import { mockState } from "../src/mock";
import { renderCards } from "../src/render";
import { Meta } from "../src/types";

let fails = 0;
const check = (name: string, cond: boolean) => { console.log(`${cond ? "ok" : "FAIL"}: ${name}`); if (!cond) fails++; };
const mk = (meas: number, pub: number, valid = meas + 100): Meta => ({
  schema_version: 1, vehicle_id: "uav_x", mission_id: "m", frame_id: "map", measurement_time: s2t(meas), publication_time: s2t(pub),
  sequence: 1, valid_until: s2t(valid), provenance: [], quality: 1, quality_reasons: [], authority_term: 1,
});
const NOW = 100;
check("fresh: meas age 0.2s", badgeFor(mk(99.8, 99.9), NOW).freshness === "fresh");
check(`stale: meas age ${STALE_MEAS_AGE_S + 0.5}s`, badgeFor(mk(NOW - STALE_MEAS_AGE_S - 0.5, NOW), NOW).freshness === "stale");
check(`unknown: meas age ${UNKNOWN_AGE_S + 1}s`, badgeFor(mk(NOW - UNKNOWN_AGE_S - 1, NOW), NOW).freshness === "unknown");
check("unknown: no Meta", badgeFor(null, NOW).freshness === "unknown");
check("unknown: zero measurement_time", badgeFor(mk(0, 0), NOW).freshness === "unknown");
check("stale: valid_until passed", badgeFor(mk(99.9, 99.95, 99.0), NOW).freshness === "stale");
// Republication must not hide an old measurement: fresh publication_time, old measurement_time => still stale.
const relay = badgeFor(mk(NOW - 3, NOW - 0.01), NOW);
check("relayed old measurement is stale despite fresh publication_time", relay.freshness === "stale" && (relay.pubAgeS ?? 9) < 0.1 && (relay.measAgeS ?? 0) > 2.9);

for (const n of [3, 12]) {
  const t = 1000;
  const st = mockState({ vehicles: n, staleIds: ["uav_3"], unknownIds: n >= 6 ? ["uav_6"] : [] }, t);
  check(`mock ${n}: ${n} vehicles, 1 leader`, st.drones.length === n && st.drones.filter((d) => d.role === 0).length === 1);
  const flags = new Map(st.drones.map((d) => [d.meta.vehicle_id, badgeFor(d.meta, t).freshness]));
  check(`mock ${n}: uav_3 stale`, flags.get("uav_3") === "stale");
  if (n >= 6) check(`mock ${n}: uav_6 unknown`, flags.get("uav_6") === "unknown");
  // minimal DOM stub: renderCards only assigns innerHTML
  const el = { innerHTML: "" } as unknown as HTMLElement;
  renderCards(el, st, t);
  const html = el.innerHTML;
  check(`mock ${n}: rendered stale badge`, /data-badge="stale"/.test(html) && /STALE \d/.test(html));
  if (n >= 6) check(`mock ${n}: rendered unknown badge + greyed card`, /data-badge="unknown"/.test(html) && /class="card unknown"/.test(html));
  check(`mock ${n}: one card per vehicle`, (html.match(/<article /g) ?? []).length === n);
}
console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
(globalThis as unknown as { process: { exit(c: number): void } }).process.exit(fails === 0 ? 0 : 1);
