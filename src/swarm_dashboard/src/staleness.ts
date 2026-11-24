// REQ-HUD-6: stale/unknown is computed from Meta times, never from "data arrived recently".
import type { Meta, Time } from "./types";

export const t2s = (t: Time): number => t.sec + t.nanosec * 1e-9;
export const s2t = (s: number): Time => ({ sec: Math.floor(s), nanosec: Math.round((s - Math.floor(s)) * 1e9) });

// [ENG] thresholds; tuned later, not research-established (doc 01 rule 3b).
export const STALE_MEAS_AGE_S = 1.5;   // measurement older than this => STALE
export const UNKNOWN_AGE_S = 5.0;      // older than this (or no Meta) => UNKNOWN (greyed, values hidden)

export type Freshness = "fresh" | "stale" | "unknown";
export interface Badge { freshness: Freshness; measAgeS: number | null; pubAgeS: number | null; label: string }

/** `nowS` is the HUD's sim-clock estimate (seconds). Measurement and publication ages are reported separately. */
export function badgeFor(meta: Meta | null | undefined, nowS: number): Badge {
  if (!meta || (meta.measurement_time.sec === 0 && meta.measurement_time.nanosec === 0)) {
    return { freshness: "unknown", measAgeS: null, pubAgeS: null, label: "UNKNOWN" };
  }
  const meas = nowS - t2s(meta.measurement_time);
  const pub = nowS - t2s(meta.publication_time);
  const expired = t2s(meta.valid_until) > 0 && nowS > t2s(meta.valid_until);
  let freshness: Freshness = "fresh";
  if (meas > UNKNOWN_AGE_S) freshness = "unknown";
  else if (meas > STALE_MEAS_AGE_S || expired) freshness = "stale";
  const label = freshness === "fresh" ? `${meas.toFixed(1)}s` : freshness === "stale" ? `STALE ${meas.toFixed(1)}s` : "UNKNOWN";
  return { freshness, measAgeS: meas, pubAgeS: pub, label };
}
