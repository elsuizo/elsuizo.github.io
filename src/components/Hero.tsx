import { useEffect, useState } from 'react'
import { AUTHOR } from '../site'
import CityScape from './CityScape'

const ROLES = ['robótica', 'Rust', 'ROS', 'sistemas embebidos', 'matemática aplicada']

function useTyped(words: string[], speed = 70, hold = 1400) {
  const [i, setI] = useState(0)
  const [text, setText] = useState('')
  const [deleting, setDeleting] = useState(false)

  useEffect(() => {
    const word = words[i % words.length]
    let t: ReturnType<typeof setTimeout> | undefined
    if (!deleting && text === word) t = setTimeout(() => setDeleting(true), hold)
    else if (deleting && text === '') {
      setDeleting(false)
      setI((v) => v + 1)
    } else {
      t = setTimeout(
        () => setText(deleting ? word.slice(0, text.length - 1) : word.slice(0, text.length + 1)),
        deleting ? speed / 2 : speed,
      )
    }
    return () => clearTimeout(t)
  }, [text, deleting, i, words, speed, hold])

  return text
}

export default function Hero() {
  const role = useTyped(ROLES)

  return (
    <section className="hero" id="top">
      <div className="hero__city" aria-hidden="true">
        <CityScape />
      </div>
      <div className="hero__grid" aria-hidden="true" />

      <div className="hero__content">
        <p className="hero__kicker">
          <span className="tag tag--yellow">SYS://</span> conexión establecida — sector 404, Night City
        </p>

        <h1 className="glitch" data-text="ELSUIZO">ELSUIZO</h1>

        <p className="hero__role">
          <span className="hero__prompt">&gt;</span> {AUTHOR} // <span className="neon-cyan">{role}</span>
          <span className="caret" aria-hidden="true">_</span>
        </p>

        <p className="hero__lede">
          Notas de campo sobre robots, compiladores que no te dejan equivocarte y código que
          se mueve en el mundo físico.
        </p>

        <div className="hero__actions">
          <a className="btn btn--primary" href="#logs">
            <span>Acceder a los logs</span>
          </a>
          <a className="btn btn--ghost" href="#shell">
            <span>Abrir terminal</span>
          </a>
        </div>
      </div>
    </section>
  )
}
