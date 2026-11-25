// Wires the keyboard and the control buttons to the operator gateway. Everything leaves through OperatorGateway
// (OperatorRequest on /operator/request, guarded in rosbridge.ts); this file owns no socket and names no topic.
import type { OperatorGateway } from "./gateway";
import { Command, COMMAND_KEYS, commandRequests, Deadman, Payload, SEND_PERIOD_MS } from "./keyboard";
import type { ModeView } from "./mode";
import type { OperatorAck } from "./types";

const ACK_WAIT_MS = 2000; // [ENG]
const NAMES: Record<Command, string> = { toggle: "TOGGLE MODE", hold: "HOLD", release: "RELEASE HOLD" };

export interface ControlElements {
  toggle: HTMLButtonElement; hold: HTMLButtonElement; release: HTMLButtonElement;
  ack: HTMLElement;        // answer to the last discrete command
  stream: HTMLElement;     // deadman state and the velocity being requested
}
export interface Listeners { addEventListener(type: string, fn: (e: any) => void): void }
export interface ControlOptions {
  gateway: OperatorGateway; mode: () => ModeView["requested"]; el: ControlElements;
  win: Listeners; doc: Listeners & { hidden?: boolean };
  now?: () => number; every?: (fn: () => void, ms: number) => void; later?: (fn: () => void, ms: number) => void;
}

export function startControls(o: ControlOptions): Deadman {
  const now = o.now ?? (() => performance.now());
  const every = o.every ?? ((fn, ms) => void setInterval(fn, ms));
  const later = o.later ?? ((fn, ms) => void setTimeout(fn, ms));
  const deadman = new Deadman();
  let streamAck = "", sending = false;

  o.gateway.onStreamAck = (a: OperatorAck) => { streamAck = a.accepted ? "accepted" : `rejected: ${a.reason}`; };

  const showStream = (text: string, state: string) => {
    if (o.el.stream.textContent !== text) o.el.stream.textContent = text;
    o.el.stream.dataset.state = state;
  };

  async function discrete(cmd: Command, payloads: Payload[]): Promise<void> {
    const label = NAMES[cmd];
    try {
      o.el.ack.textContent = `${label} sent, awaiting ack`;
      const replies = payloads.map((p) => o.gateway.request(p));
      const all = await Promise.race([Promise.all(replies), new Promise<null>((r) => later(() => r(null), ACK_WAIT_MS))]);
      if (!all) { o.el.ack.textContent = `${label} sent, NO ACK`; return; }
      const refused = all.find((a) => !a.accepted);
      o.el.ack.textContent = `${label} ${refused ? "rejected" : "acknowledged"} (${(refused ?? all[all.length - 1]).reason})`;
    } catch (e) { o.el.ack.textContent = `${label} not sent (${(e as Error).message})`; }
  }

  function command(cmd: Command): void {
    deadman.interrupt();
    const mode = o.mode(), payloads = commandRequests(cmd, mode);
    if (!payloads.length) { o.el.ack.textContent = `${NAMES[cmd]} not sent (leader mode unknown)`; return; }
    if (cmd === "release" && mode === "MANUAL LEADER") {
      // the zero-velocity request only lifts the hold if the gateway sees it as a fresh press
      const wait = Math.max(0, deadman.freshAtMs() - now());
      o.el.ack.textContent = `${NAMES[cmd]} pending`;
      later(() => { deadman.noteVelocity(now()); void discrete(cmd, payloads); }, wait);
      return;
    }
    void discrete(cmd, payloads);
  }

  const inField = (e: any) => /^(INPUT|SELECT|TEXTAREA)$/.test(e.composedPath?.()[0]?.tagName ?? "");
  o.win.addEventListener("keydown", (e) => {
    if (inField(e)) return;
    if (!deadman.keyDown(e)) return;
    e.preventDefault();
    const cmd = COMMAND_KEYS[e.code];
    if (cmd && !e.repeat) command(cmd);
  });
  o.win.addEventListener("keyup", (e) => { if (deadman.keyUp(e)) e.preventDefault(); });
  o.win.addEventListener("blur", () => deadman.releaseAll());
  o.win.addEventListener("pagehide", () => deadman.releaseAll());
  o.doc.addEventListener("visibilitychange", () => { if (o.doc.hidden) deadman.releaseAll(); });

  for (const cmd of ["toggle", "hold", "release"] as const) {
    // blur: a focused button would otherwise be clicked again by the Space (HOLD) key
    o.el[cmd].addEventListener("click", () => { o.el[cmd].blur(); command(cmd); });
  }

  every(() => {
    const v = deadman.tick(now());
    if (!v) {
      if (sending) { sending = false; streamAck = ""; }
      showStream("deadman released: no velocity requested", "idle");
      return;
    }
    const f = (n: number | undefined) => (n ?? 0).toFixed(1);
    const text = `fwd ${f(v.velocity?.x)} · left ${f(v.velocity?.y)} · climb ${f(v.climb_rate)} m/s · yaw ${f(v.yaw_rate)} rad/s`;
    try {
      o.gateway.stream(v);
      sending = true;
      showStream(`MOVING requested: ${text}${streamAck ? ` · ${streamAck}` : ""}`, streamAck.startsWith("rejected") ? "rejected" : "active");
    } catch (e) {
      deadman.releaseAll();
      showStream(`velocity not sent (${(e as Error).message})`, "rejected");
    }
  }, SEND_PERIOD_MS);
  return deadman;
}
