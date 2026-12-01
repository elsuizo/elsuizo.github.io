/**
 * Una "batiseñal" con el logo de Rust: un reflector en una terraza proyecta
 * un haz de luz que dibuja el logo sobre las nubes.
 * Todo en coordenadas del viewBox de CityScape (1600 × 640).
 */
import { siRust } from 'simple-icons'

const SPOT = { x: 1318, y: 150, rx: 112, ry: 86 } // donde pega la luz en el cielo
const LAMP = { x: 1492, y: 448 } // el reflector
const LOGO_R = 60 // radio del logo dentro de la mancha de luz

/** El barrido gira alrededor del reflector (ver .signal__sweep en styles.css). */
const PIVOT = { transformOrigin: `${LAMP.x}px ${LAMP.y}px` }

// Trazado del logo de Rust de simple-icons (CC0), en un viewBox de 24 × 24
const LOGO_PATH = siRust.path

/** Haz de luz + mancha luminosa con el logo. Va detrás de los edificios del frente. */
export function SignalSky() {
  // extremos del haz: perpendiculares a la dirección reflector -> mancha
  const dx = SPOT.x - LAMP.x
  const dy = SPOT.y - LAMP.y
  const len = Math.hypot(dx, dy)
  const nx = -dy / len
  const ny = dx / len
  const half = SPOT.rx * 0.92
  const a = { x: SPOT.x + nx * half, y: SPOT.y + ny * half }
  const b = { x: SPOT.x - nx * half, y: SPOT.y - ny * half }

  return (
    <g className="signal">
      <defs>
        <linearGradient id="signal-beam" gradientUnits="userSpaceOnUse" x1={LAMP.x} y1={LAMP.y} x2={SPOT.x} y2={SPOT.y}>
          <stop offset="0" stopColor="#f2f2f6" stopOpacity="0.5" />
          <stop offset="0.6" stopColor="#b9b9c6" stopOpacity="0.15" />
          <stop offset="1" stopColor="#b9b9c6" stopOpacity="0.07" />
        </linearGradient>
        <radialGradient id="signal-spot">
          <stop offset="0" stopColor="#f4f4f8" stopOpacity="0.9" />
          <stop offset="0.7" stopColor="#c9c9d4" stopOpacity="0.7" />
          <stop offset="0.9" stopColor="#9d9dac" stopOpacity="0.3" />
          <stop offset="1" stopColor="#9d9dac" stopOpacity="0" />
        </radialGradient>
        <filter id="signal-blur" x="-50%" y="-50%" width="200%" height="200%">
          <feGaussianBlur stdDeviation="14" />
        </filter>
      </defs>

      {/* nubes donde rebota la luz */}
      <g filter="url(#signal-blur)" fill="#2a1d45">
        <ellipse cx={SPOT.x - 150} cy={SPOT.y + 10} rx={130} ry={34} opacity={0.7} />
        <ellipse cx={SPOT.x + 140} cy={SPOT.y - 20} rx={150} ry={30} opacity={0.6} />
        <ellipse cx={SPOT.x + 10} cy={SPOT.y + 70} rx={170} ry={26} opacity={0.5} />
      </g>

      {/* el haz y la mancha giran juntos alrededor del reflector */}
      <g className="signal__sweep" style={PIVOT}>
        <polygon
          points={`${LAMP.x - 4},${LAMP.y} ${a.x},${a.y} ${b.x},${b.y} ${LAMP.x + 4},${LAMP.y}`}
          fill="url(#signal-beam)"
          className="signal__beam"
        />

        {/* la mancha de luz con el logo recortado en sombra */}
        <g className="signal__spot">
          <ellipse cx={SPOT.x} cy={SPOT.y} rx={SPOT.rx * 1.35} ry={SPOT.ry * 1.35} fill="#c9c9d4" opacity={0.1} filter="url(#signal-blur)" />
          <ellipse cx={SPOT.x} cy={SPOT.y} rx={SPOT.rx} ry={SPOT.ry} fill="url(#signal-spot)" />
          <g
            transform={`translate(${SPOT.x} ${SPOT.y}) scale(${LOGO_R / 12} ${(LOGO_R / 12) * (SPOT.ry / SPOT.rx)}) rotate(-4) translate(-12 -12)`}
            fill="#0b0814"
            opacity={0.9}
          >
            <path d={LOGO_PATH} />
          </g>
        </g>
      </g>
    </g>
  )
}

/** El reflector sobre su terraza. Va delante de todo. */
export function SignalLamp() {
  const angle = (Math.atan2(SPOT.y - LAMP.y, SPOT.x - LAMP.x) * 180) / Math.PI
  return (
    <g className="signal__lamp">
      {/* edificio que sostiene el reflector */}
      <rect x={LAMP.x - 46} y={LAMP.y + 16} width={92} height={640 - LAMP.y - 16} fill="#07050d" />
      <rect x={LAMP.x - 46} y={LAMP.y + 16} width={92} height={2} fill="#c9c9d4" opacity={0.4} />
      <rect x={LAMP.x - 4} y={LAMP.y + 2} width={8} height={16} fill="#1c1233" />
      {/* carcasa del reflector apuntando al cielo */}
      <g className="signal__sweep" style={PIVOT}>
        <g transform={`translate(${LAMP.x} ${LAMP.y}) rotate(${angle})`}>
          <rect x={-8} y={-9} width={22} height={18} rx={2} fill="#1c1233" stroke="#3a2a5e" />
          <ellipse cx={14} cy={0} rx={3} ry={9} fill="#f4f4f8" />
        </g>
      </g>
      <circle cx={LAMP.x} cy={LAMP.y} r={20} fill="#c9c9d4" opacity={0.25} filter="url(#signal-blur)" />
    </g>
  )
}
