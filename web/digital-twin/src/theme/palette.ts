/** ATLAS colour tokens for canvas drawing. Same values as tokens.css; keep the two files in step. */
export const PALETTE = {
  ground0: '#0d0e0f', ground: '#121314', surface1: '#191a1c', surface2: '#202225', surface3: '#292b2e',
  line: '#2c2e31', lineStrong: '#3e4145', control: '#70757b',
  text: '#ecebe8', text2: '#b9b7b2', muted: '#8f8d88',
  accent: '#4d8fe0', accentStrong: '#2f6dbd', accentText: '#8fbaf0', accentSoft: '#172739',
  ok: '#3fa35b', okText: '#86d39a', warn: '#e0a228', warnText: '#f1c76e', warnSoft: '#302410',
  caution: '#e8782e', alarm: '#e5534b', alarmText: '#f49c95', brand: '#f5c400',
  /** Fixed by the rendered 3D scene (perception was trained on it): never restyle these. */
  worldAmr: '#53debc', worldForklift: '#f4b64f', worldWorker: '#f18e82', worldPallet: '#c98a46',
} as const;

/** `rgba()` of a `#rrggbb` token. */
export function alpha(hex: string, a: number): string {
  const n = parseInt(hex.slice(1), 16);
  return `rgba(${n >> 16},${(n >> 8) & 255},${n & 255},${a})`;
}

/** Detection classes drawn over camera frames (UI overlay, not part of the rendered scene). */
export const DETECTION_COLOURS: Record<string, string> = {
  person: '#f0726a', forklift: PALETTE.worldForklift, amr: PALETTE.worldAmr, pallet: '#c9a27a', box: PALETTE.accentText, cone: PALETTE.caution,
};
