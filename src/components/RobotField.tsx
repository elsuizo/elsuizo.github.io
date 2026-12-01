import { useEffect, useRef, useState } from 'react'

// Radar en miniatura: el robot sigue una trayectoria fija y cada obstaculo
// se marca cuando entra en su radio de deteccion. La telemetria se muestra en
// metros (una celda de la grilla = 0.5 m).
const W = 720
const H = 300
const CELL = 20
const RADIUS = 70
const M_PER_PX = 0.5 / CELL

const OBSTACLES = [
  { id: 'OBS-1', x: 150, y: 90, r: 18 },
  { id: 'OBS-2', x: 270, y: 215, r: 24 },
  { id: 'OBS-3', x: 400, y: 80, r: 16 },
  { id: 'OBS-4', x: 520, y: 200, r: 22 },
  { id: 'OBS-5', x: 630, y: 100, r: 14 },
]

const PATH =
  'M 30 250 C 90 250, 90 160, 170 160 S 230 120, 300 130 S 360 230, 430 190 S 470 90, 560 120 S 650 250, 700 220'

export default function RobotField() {
  const pathRef = useRef<SVGPathElement>(null)
  const [pose, setPose] = useState({ x: 30, y: 250, a: 0, progress: 0 })

  useEffect(() => {
    const path = pathRef.current
    if (!path) return
    const total = path.getTotalLength()
    const at = (t: number) => {
      const len = t * total
      const p = path.getPointAtLength(len)
      const q = path.getPointAtLength(Math.min(total, len + 1))
      return { x: p.x, y: p.y, a: (Math.atan2(q.y - p.y, q.x - p.x) * 180) / Math.PI, progress: t }
    }

    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) {
      setPose(at(0.62))
      return
    }

    const DURATION = 14000
    let start: number | null = null
    let raf = 0
    const tick = (now: number) => {
      start ??= now
      setPose(at(((now - start) % DURATION) / DURATION))
      raf = requestAnimationFrame(tick)
    }
    raf = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(raf)
  }, [])

  const cols = Array.from({ length: W / CELL + 1 }, (_, i) => i * CELL)
  const rows = Array.from({ length: H / CELL + 1 }, (_, i) => i * CELL)

  const ranged = OBSTACLES.map((o) => ({ ...o, d: Math.hypot(o.x - pose.x, o.y - pose.y) - o.r }))
  const nearest = ranged.reduce((a, b) => (b.d < a.d ? b : a))
  const alert = nearest.d < RADIUS
  const heading = ((-pose.a % 360) + 360) % 360

  return (
    <div className={alert ? 'radar alert' : 'radar'}>
      <svg
        viewBox={`0 0 ${W} ${H}`}
        role="img"
        aria-label="Un robot recorre un mapa en grilla y marca los obstáculos cercanos"
      >
        <defs>
          <filter id="glow" x="-50%" y="-50%" width="200%" height="200%">
            <feGaussianBlur stdDeviation="3" result="b" />
            <feMerge>
              <feMergeNode in="b" />
              <feMergeNode in="SourceGraphic" />
            </feMerge>
          </filter>
        </defs>

        <g className="grid">
          {cols.map((x) => (
            <line key={`c${x}`} x1={x} y1={0} x2={x} y2={H} className={x % 100 === 0 ? 'major' : undefined} />
          ))}
          {rows.map((y) => (
            <line key={`r${y}`} x1={0} y1={y} x2={W} y2={y} className={y % 100 === 0 ? 'major' : undefined} />
          ))}
        </g>

        <path ref={pathRef} d={PATH} className="track" />
        <path
          d={PATH}
          className="trail"
          pathLength={1}
          strokeDasharray="1"
          strokeDashoffset={1 - pose.progress}
          filter="url(#glow)"
        />

        {ranged.map((o) => {
          const near = o.d < RADIUS
          return (
            <g key={o.id} className={near ? 'obstacle near' : 'obstacle'}>
              <circle cx={o.x} cy={o.y} r={o.r} filter={near ? 'url(#glow)' : undefined} />
              <text x={o.x + o.r + 6} y={o.y - o.r + 4}>
                {o.id}
              </text>
              {near && <line x1={pose.x} y1={pose.y} x2={o.x} y2={o.y} className="ray" />}
            </g>
          )
        })}

        <circle cx={pose.x} cy={pose.y} r={RADIUS} className="sensor" />
        <g transform={`translate(${pose.x} ${pose.y}) rotate(${pose.a})`} className="robot" filter="url(#glow)">
          <path d="M 13 0 L -9 -9 L -4 0 L -9 9 Z" />
        </g>
      </svg>

      <dl className="telemetry" aria-hidden="true">
        <div>
          <dt>pos</dt>
          <dd>
            {(pose.x * M_PER_PX).toFixed(2)}, {((H - pose.y) * M_PER_PX).toFixed(2)} m
          </dd>
        </div>
        <div>
          <dt>rumbo</dt>
          <dd>{heading.toFixed(0).padStart(3, '0')}°</dd>
        </div>
        <div>
          <dt>más cerca</dt>
          <dd>
            {nearest.id} a {(Math.max(0, nearest.d) * M_PER_PX).toFixed(2)} m
          </dd>
        </div>
        <div className="status">
          <dt>estado</dt>
          <dd>{alert ? 'obstáculo en radio' : 'despejado'}</dd>
        </div>
      </dl>
    </div>
  )
}
