import { Fragment, memo, useMemo, type ReactElement } from 'react'
import { SignalLamp, SignalSky } from './RustSignal'

/** PRNG determinista (mulberry32): la ciudad es siempre la misma en cada carga. */
function rng(seed: number) {
  return () => {
    seed |= 0
    seed = (seed + 0x6d2b79f5) | 0
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

const W = 1600
const H = 640
const WINDOW_COLORS = ['#05d9e8', '#05d9e8', '#ff2a6d', '#f9f002', '#b88cff']

interface Layer {
  seed: number
  fill: string
  minW: number
  maxW: number
  minH: number
  maxH: number
  gap: number
  windows: number // probabilidad de ventana encendida
  windowOpacity: number
  neon?: boolean // bordes de neón y antenas
}

const LAYERS: Layer[] = [
  { seed: 7, fill: '#1c1233', minW: 40, maxW: 90, minH: 220, maxH: 520, gap: 6, windows: 0.12, windowOpacity: 0.35 },
  { seed: 21, fill: '#120b22', minW: 60, maxW: 130, minH: 150, maxH: 420, gap: 10, windows: 0.2, windowOpacity: 0.6, neon: true },
  { seed: 42, fill: '#07050d', minW: 90, maxW: 190, minH: 70, maxH: 260, gap: 14, windows: 0.26, windowOpacity: 0.9, neon: true },
]

function buildLayer(layer: Layer, index: number) {
  const r = rng(layer.seed)
  const shapes: ReactElement[] = []
  const lights: ReactElement[] = []
  let x = -20 - r() * 40
  let i = 0
  let billboard = false

  while (x < W + 20) {
    const w = layer.minW + r() * (layer.maxW - layer.minW)
    // más altos hacia la derecha, para dejar respirar al texto de la izquierda
    const bias = 0.55 + 0.45 * (x / W)
    const h = (layer.minH + r() * (layer.maxH - layer.minH)) * bias
    const top = H - h
    const key = `${index}-${i++}`

    // cuerpo + corona escalonada o techo inclinado
    const crown = r()
    if (crown < 0.3) {
      const cw = w * (0.4 + r() * 0.3)
      const ch = 12 + r() * 30
      shapes.push(
        <g key={key}>
          <rect x={x} y={top} width={w} height={h} fill={layer.fill} />
          <rect x={x + (w - cw) / 2} y={top - ch} width={cw} height={ch} fill={layer.fill} />
        </g>,
      )
    } else if (crown < 0.45) {
      const slant = 20 + r() * 40
      shapes.push(
        <polygon
          key={key}
          points={`${x},${H} ${x},${top + slant} ${x + w},${top} ${x + w},${H}`}
          fill={layer.fill}
        />,
      )
    } else {
      shapes.push(<rect key={key} x={x} y={top} width={w} height={h} fill={layer.fill} />)
    }

    // ventanas
    const cols = Math.max(2, Math.floor(w / 12))
    const rows = Math.floor((h - 20) / 14)
    const cellW = w / cols
    for (let row = 0; row < rows; row++) {
      for (let col = 0; col < cols; col++) {
        if (r() > layer.windows) continue
        const color = WINDOW_COLORS[Math.floor(r() * WINDOW_COLORS.length)]
        const flicker = r() < 0.04
        lights.push(
          <rect
            key={`${key}-w${row}-${col}`}
            className={flicker ? 'city__flicker' : undefined}
            style={flicker ? { animationDelay: `${(r() * 6).toFixed(2)}s` } : undefined}
            x={x + col * cellW + cellW * 0.25}
            y={top + 14 + row * 14}
            width={cellW * 0.5}
            height={6}
            fill={color}
            opacity={layer.windowOpacity * (0.5 + r() * 0.5)}
          />,
        )
      }
    }

    // franjas de luz verticales en las torres del fondo
    if (index === 0 && r() < 0.3) {
      lights.push(
        <rect
          key={`${key}-strip`}
          x={x + w / 2 - 1}
          y={top + 10}
          width={2}
          height={h - 10}
          fill={r() < 0.5 ? '#05d9e8' : '#b88cff'}
          opacity={0.35}
        />,
      )
    }

    // un cartel holográfico en la fachada de un edificio del frente
    let hasBillboard = false
    if (index === 2 && !billboard && x > W * 0.6 && w > 110 && h > 150) {
      billboard = hasBillboard = true
      const bw = w - 24
      lights.push(
        <g key={`${key}-billboard`} className="city__flicker-slow">
          <rect x={x + 12} y={top + 18} width={bw} height={44} fill="#071a22" stroke="#05d9e8" strokeWidth={1.5} />
          <text
            x={x + 12 + bw / 2}
            y={top + 50}
            textAnchor="middle"
            fontFamily="'Chakra Petch', sans-serif"
            fontWeight={700}
            fontSize={28}
            letterSpacing={4}
            fill="#ff2a6d"
          >
            RUST
          </text>
        </g>,
      )
    }

    if (layer.neon) {
      // antena con luz roja que parpadea
      if (r() < 0.35 && h > 150) {
        const ax = x + w * (0.3 + r() * 0.4)
        const ah = 25 + r() * 50
        shapes.push(
          <line key={`${key}-ant`} x1={ax} y1={top} x2={ax} y2={top - ah} stroke="#3a2a5e" strokeWidth={2} />,
        )
        lights.push(
          <circle
            key={`${key}-beacon`}
            className="city__beacon"
            style={{ animationDelay: `${(r() * 2).toFixed(2)}s` }}
            cx={ax}
            cy={top - ah}
            r={3}
            fill="#ff2a6d"
          />,
        )
      }
      // borde de neón en la terraza
      if (r() < 0.25) {
        lights.push(
          <line
            key={`${key}-edge`}
            x1={x}
            y1={top + 1}
            x2={x + w}
            y2={top + 1}
            stroke={r() < 0.5 ? '#05d9e8' : '#ff2a6d'}
            strokeWidth={2}
            className="city__neon"
          />,
        )
      }
      // cartel vertical de neón
      if (index === 2 && r() < 0.18 && h > 140 && !hasBillboard) {
        const sx = x + w - 14
        const sh = 50 + r() * 50
        lights.push(
          <rect
            key={`${key}-sign`}
            x={sx}
            y={top + 20}
            width={8}
            height={sh}
            rx={2}
            fill="none"
            stroke={r() < 0.5 ? '#ff2a6d' : '#f9f002'}
            strokeWidth={2}
            className="city__neon city__flicker-slow"
          />,
        )
      }
    }

    x += w + layer.gap * r()
  }

  return { shapes, lights }
}

function CityScape() {
  const layers = useMemo(() => LAYERS.map(buildLayer), [])

  return (
    <svg
      className="city"
      viewBox={`0 0 ${W} ${H}`}
      preserveAspectRatio="xMaxYMax slice"
      aria-hidden="true"
      focusable="false"
    >
      <defs>
        <linearGradient id="city-sky" x1="0" y1="0" x2="0" y2="1">
          <stop offset="0" stopColor="#7b2cff" stopOpacity="0" />
          <stop offset="0.65" stopColor="#7b2cff" stopOpacity="0.22" />
          <stop offset="1" stopColor="#ff2a6d" stopOpacity="0.45" />
        </linearGradient>
        <linearGradient id="city-fog" x1="0" y1="0" x2="0" y2="1">
          <stop offset="0" stopColor="#ff2a6d" stopOpacity="0" />
          <stop offset="1" stopColor="#ff2a6d" stopOpacity="0.28" />
        </linearGradient>
        <filter id="city-glow" x="-20%" y="-20%" width="140%" height="140%">
          <feGaussianBlur stdDeviation="2.2" result="b" />
          <feMerge>
            <feMergeNode in="b" />
            <feMergeNode in="SourceGraphic" />
          </feMerge>
        </filter>
      </defs>

      {/* resplandor del horizonte */}
      <rect x="0" y={H * 0.3} width={W} height={H * 0.7} fill="url(#city-sky)" />

      {layers.map((l, i) => (
        <Fragment key={i}>
          <g className={`city__layer city__layer--${i}`}>
            {l.shapes}
            <g filter={i > 0 ? 'url(#city-glow)' : undefined}>{l.lights}</g>
            {i === 1 && <rect x="0" y={H * 0.55} width={W} height={H * 0.45} fill="url(#city-fog)" />}
          </g>
          {/* la batiseñal pasa por delante de las torres del fondo */}
          {i === 0 && <SignalSky />}
        </Fragment>
      ))}

      <SignalLamp />

      {/* autos voladores */}
      <g className="city__traffic" filter="url(#city-glow)">
        <g className="city__car city__car--1">
          <rect width="16" height="3" rx="1.5" fill="#05d9e8" />
          <rect x="-40" y="1" width="40" height="1" fill="#05d9e8" opacity="0.35" />
        </g>
        <g className="city__car city__car--2">
          <rect width="12" height="3" rx="1.5" fill="#ff2a6d" />
          <rect x="12" y="1" width="34" height="1" fill="#ff2a6d" opacity="0.35" />
        </g>
        <g className="city__car city__car--3">
          <rect width="10" height="2" rx="1" fill="#f9f002" />
          <rect x="-28" y="0.5" width="28" height="1" fill="#f9f002" opacity="0.3" />
        </g>
      </g>
    </svg>
  )
}

export default memo(CityScape)
