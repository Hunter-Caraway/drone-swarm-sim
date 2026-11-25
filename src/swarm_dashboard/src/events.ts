// Safety-event feed. A condition that persists is re-published about once a second; those repeats are folded into one counted row
// so they cannot push other events out of the list. Different vehicle, rule or action => separate rows.
import { t2s } from "./staleness";
import type { SafetyEvent } from "./types";

export const MAX_EVENTS = 100;    // [ENG] rows kept
export const REPEAT_GAP_S = 3;    // [ENG] same vehicle + rule + action again within this time = the same ongoing condition

/** Returns the new list, newest first. The row keeps the latest time and detail. */
export function addEvent(list: SafetyEvent[], ev: SafetyEvent): SafetyEvent[] {
  const at = t2s(ev.meta.publication_time);
  const i = list.findIndex((e) => e.meta.vehicle_id === ev.meta.vehicle_id && e.rule_id === ev.rule_id && e.action === ev.action
    && Math.abs(at - t2s(e.meta.publication_time)) <= REPEAT_GAP_S);
  const count = i < 0 ? 1 : (list[i].count ?? 1) + 1;
  return [{ ...ev, count }, ...list.filter((_, k) => k !== i)].slice(0, MAX_EVENTS);
}
