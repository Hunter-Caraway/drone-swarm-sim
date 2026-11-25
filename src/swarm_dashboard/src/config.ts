// Runtime configuration. config.json is written next to the page by swarm_bringup/launch/hud.launch.py from config/vehicles.yaml;
// URL parameters override it. Without config.json or ?ws= / ?vehicles= the HUD runs in the offline mock mode.
export interface VehicleConfig { id: string; namespace: string; initial_role: "leader" | "scout" }
export interface HudConfig { mode: "mock" | "live"; wsUrl: string; vehicles: VehicleConfig[] }
export interface ServedConfig { vehicles?: VehicleConfig[]; ws_port?: number }

export const DEFAULT_WS_PORT = 9090; // scripts/sim publishes the next free host port if 9090 is busy
// Fallback list if no config.json is served; mirrors config/vehicles.yaml [ENG].
export const DEFAULT_VEHICLES: VehicleConfig[] = [1, 2, 3].map((n) => ({ id: `uav_${n}`, namespace: `/uav_${n}`, initial_role: n === 1 ? "leader" : "scout" }));

export function resolveConfig(query: string, host: string, served: ServedConfig | null): HudConfig {
  const q = new URLSearchParams(query);
  const ids = (q.get("vehicles") ?? "").split(",").map((s) => s.trim()).filter((s) => /^[A-Za-z][A-Za-z0-9_]*$/.test(s));
  const base = served?.vehicles?.length ? served.vehicles : DEFAULT_VEHICLES;
  const vehicles = ids.length
    ? ids.map((id) => base.find((v) => v.id === id) ?? { id, namespace: `/${id}`, initial_role: "scout" as const })
    : base;
  const forced = q.get("mode");
  const live = forced === "live" || (forced !== "mock" && (served !== null || q.has("ws") || ids.length > 0));
  return { mode: live ? "live" : "mock", wsUrl: q.get("ws") ?? `ws://${host || "localhost"}:${served?.ws_port ?? DEFAULT_WS_PORT}`, vehicles };
}

export async function loadServedConfig(): Promise<ServedConfig | null> {
  try { const r = await fetch("config.json"); return r.ok ? ((await r.json()) as ServedConfig) : null; } catch { return null; }
}
