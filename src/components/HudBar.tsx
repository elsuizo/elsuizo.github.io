import { useEffect, useState } from 'react'
import { Link } from 'react-router-dom'
import { GITHUB, LINKEDIN } from '../site'

const pad = (n: number) => String(n).padStart(2, '0')

export default function HudBar() {
  const [now, setNow] = useState(() => new Date())
  useEffect(() => {
    const id = setInterval(() => setNow(new Date()), 1000)
    return () => clearInterval(id)
  }, [])

  return (
    <header className="hud">
      <Link className="hud__brand" to="/">
        <span className="hud__dot" /> ELSUIZO<span className="hud__dim">.node</span>
      </Link>
      <nav className="hud__nav">
        <Link to="/#logs">/logs</Link>
        <Link to="/#shell" className="hud__optional">/shell</Link>
        <a href={GITHUB} target="_blank" rel="noreferrer">/github</a>
        <a href={LINKEDIN} target="_blank" rel="noreferrer">/linkedin</a>
      </nav>
      <div className="hud__stats" aria-hidden="true">
        <span>NET <b className="ok">ONLINE</b></span>
        <span>{pad(now.getHours())}:{pad(now.getMinutes())}:{pad(now.getSeconds())}</span>
      </div>
    </header>
  )
}
