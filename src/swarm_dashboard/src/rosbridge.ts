// Live rosbridge transport (ADR-4 default: rosbridge v2 JSON protocol over a websocket).
// The ONLY file that owns a socket. Every outgoing frame passes checkOutbound() on the exact text that is about to be sent:
// the HUD may advertise/publish ONLY OperatorRequest on the gateway request topic (REQ-HUD-10); everything else it sends is
// subscribe/unsubscribe. Any other op (service calls, actions, ...) or topic throws and nothing leaves the browser.
// This guard protects against defects in HUD code. It is not a security boundary against other websocket clients; the bridge
// applies its own allow-list (swarm_bringup/launch/hud.launch.py).
import { GATEWAY_REQUEST_TOPIC, GatewayTransport } from "./gateway";
import type { OperatorRequest } from "./types";

export const REQUEST_MSG_TYPE = "swarm_interfaces/msg/OperatorRequest";
const RECONNECT_MS = 1000; // [ENG]

export class PublishBlocked extends Error {
  constructor(why: string) { super(`blocked publish: ${why}; only ${REQUEST_MSG_TYPE} on ${GATEWAY_REQUEST_TOPIC} may leave the HUD`); this.name = "PublishBlocked"; }
}

/** Throws unless `text` is an allowed outgoing rosbridge frame. Checks the serialized form, i.e. exactly what would be sent. */
export function checkOutbound(text: string): void {
  const f = JSON.parse(text) as { op?: unknown; topic?: unknown; type?: unknown };
  const topic = JSON.stringify(f.topic);
  switch (f.op) {
    case "subscribe":
    case "unsubscribe":
      if (typeof f.topic !== "string") throw new PublishBlocked(`${f.op} without a topic`);
      return;
    case "advertise":
    case "publish":
      if (f.topic !== GATEWAY_REQUEST_TOPIC) throw new PublishBlocked(`${f.op} on topic ${topic}`);
      if (f.op === "advertise" ? f.type !== REQUEST_MSG_TYPE : f.type !== undefined && f.type !== REQUEST_MSG_TYPE) throw new PublishBlocked(`${f.op} with type ${JSON.stringify(f.type)}`);
      return;
    default:
      throw new PublishBlocked(`rosbridge op ${JSON.stringify(f.op)}`);
  }
}

export interface Socket {
  readyState: number;
  send(data: string): void;
  close(): void;
  onopen: ((e?: unknown) => void) | null;
  onclose: ((e?: unknown) => void) | null;
  onerror: ((e?: unknown) => void) | null;
  onmessage: ((e: { data: unknown }) => void) | null;
}
export interface SubscribeOptions { throttleMs?: number; queueLength?: number }
interface Subscription { topic: string; type: string; opts: SubscribeOptions; cb: (msg: any) => void }
export type ConnState = "connecting" | "connected" | "disconnected";

export class RosbridgeClient implements GatewayTransport {
  #ws: Socket | null = null;
  #subs = new Map<string, Subscription>();
  #closed = false;
  state: ConnState = "disconnected";
  lastBridgeStatus = "";

  constructor(readonly url: string, private makeSocket: (url: string) => Socket = (u) => new WebSocket(u) as unknown as Socket,
    private retryMs = RECONNECT_MS) {}

  connect(): void {
    if (this.#closed) return;
    this.state = "connecting";
    const ws = this.makeSocket(this.url);
    this.#ws = ws;
    ws.onopen = () => {
      this.state = "connected";
      this.advertise(GATEWAY_REQUEST_TOPIC, REQUEST_MSG_TYPE);
      for (const s of this.#subs.values()) this.#subscribeFrame(s);
    };
    ws.onmessage = (e) => this.#receive(e.data);
    ws.onerror = () => {};
    ws.onclose = () => {
      this.state = "disconnected";
      if (this.#ws === ws) this.#ws = null;
      if (!this.#closed) setTimeout(() => this.connect(), this.retryMs);
    };
  }
  close(): void { this.#closed = true; this.#ws?.close(); }

  subscribe(topic: string, type: string, cb: (msg: any) => void, opts: SubscribeOptions = {}): void {
    const s = { topic, type, cb, opts };
    this.#subs.set(topic, s);
    if (this.state === "connected") this.#subscribeFrame(s);
  }

  advertise(topic: string, type: string): void { this.#transmit({ op: "advertise", topic, type }); }

  publish(topic: string, msg: object): void { this.#transmit({ op: "publish", topic, msg }); }

  /** GatewayTransport. Never queued: if the bridge is down an operator request fails now instead of being replayed later. */
  send(topic: string, req: OperatorRequest): void { this.publish(topic, req); }

  #subscribeFrame(s: Subscription): void {
    this.#transmit({ op: "subscribe", topic: s.topic, type: s.type, throttle_rate: s.opts.throttleMs ?? 0, queue_length: s.opts.queueLength ?? 1 });
  }

  #transmit(frame: object): void {
    const text = JSON.stringify(frame);
    checkOutbound(text); // first: a forbidden frame throws whether or not we are connected
    if (!this.#ws || this.state !== "connected") throw new Error("rosbridge not connected: nothing sent");
    this.#ws.send(text);
  }

  #receive(data: unknown): void {
    let f: any;
    try { f = JSON.parse(String(data)); } catch { return; }
    if (f.op === "publish") this.#subs.get(f.topic)?.cb(f.msg);
    else if (f.op === "status") { this.lastBridgeStatus = `${f.level}: ${f.msg}`; console.warn("rosbridge", this.lastBridgeStatus); }
  }
}

/** For tests (?testhooks=1): try an outgoing frame through the public transport API and report what happened. */
export function probeGuard(c: RosbridgeClient, kind: string, topic: string): string {
  try {
    if (kind === "publish") c.publish(topic, {});
    else if (kind === "advertise") c.advertise(topic, REQUEST_MSG_TYPE);
    else c.send(topic, { seq: 0, type: 2 });
    return "SENT";
  } catch (e) { return `${(e as Error).name}: ${(e as Error).message}`; }
}
