import { useEffect, useRef, useState, type FormEvent, type KeyboardEvent } from 'react'
import { useNavigate, type NavigateFunction } from 'react-router-dom'
import { allTags, posts, postPath } from '../posts'
import { AUTHOR, GITHUB, LINKEDIN } from '../site'

type Line = { t: 'sys' | 'ok' | 'err' | 'out' | 'in'; v: string }

const BOOT: Line[] = [
  { t: 'sys', v: 'ELSUIZO-OS v2.077 // kernel rust-1.x' },
  { t: 'sys', v: 'montando /dev/robots ........ [OK]' },
  { t: 'sys', v: 'cargando borrow-checker ..... [OK]' },
  { t: 'ok', v: 'Escribí "help" para ver los comandos.' },
]

function run(raw: string, navigate: NavigateFunction): Line[] | null {
  const [cmd, ...args] = raw.trim().split(/\s+/)
  switch ((cmd || '').toLowerCase()) {
    case '':
      return []
    case 'help':
      return [
        'comandos disponibles:',
        '  whoami        quién vive en este nodo',
        '  ls            lista los logs del blog',
        '  open <n>      abre el log número n',
        '  github        abre el perfil de GitHub',
        '  linkedin      abre el perfil de LinkedIn',
        '  tags          lista los tags',
        '  date          fecha del sistema',
        '  clear         limpia la pantalla',
      ].map((v): Line => ({ t: 'out', v }))
    case 'whoami':
      return [
        { t: 'out', v: `${AUTHOR} — alias elsuizo.` },
        { t: 'out', v: 'Robótica, Rust, ROS y matemática que se mueve.' },
      ]
    case 'ls':
      return posts.map((p, i): Line => ({
        t: 'out',
        v: `  [${i + 1}] ${p.date}  ${p.title}`,
      }))
    case 'open': {
      const n = Number(args[0])
      const p = posts[n - 1]
      if (!p) return [{ t: 'err', v: `open: índice inválido "${args[0] ?? ''}" (probá con ls)` }]
      setTimeout(() => navigate(postPath(p)), 350)
      return [{ t: 'ok', v: `conectando a ${postPath(p)} ...` }]
    }
    case 'github':
      window.open(GITHUB, '_blank', 'noopener')
      return [{ t: 'ok', v: `abriendo ${GITHUB}` }]
    case 'linkedin':
      window.open(LINKEDIN, '_blank', 'noopener')
      return [{ t: 'ok', v: `abriendo ${LINKEDIN}` }]
    case 'tags':
      return [{ t: 'out', v: allTags.map((t) => `#${t}`).join('  ') }]
    case 'date':
      return [{ t: 'out', v: new Date().toString() }]
    case 'sudo':
      return [{ t: 'err', v: 'acceso denegado: este incidente será reportado a Arasaka.' }]
    case 'clear':
      return null
    default:
      return [{ t: 'err', v: `${cmd}: comando no encontrado` }]
  }
}

export default function Terminal() {
  const navigate = useNavigate()
  const [lines, setLines] = useState<Line[]>(BOOT)
  const [input, setInput] = useState('')
  const [history, setHistory] = useState<string[]>([])
  const [hIdx, setHIdx] = useState(-1)
  const screenRef = useRef<HTMLDivElement>(null)
  const inputRef = useRef<HTMLInputElement>(null)

  useEffect(() => {
    const el = screenRef.current
    if (el) el.scrollTop = el.scrollHeight
  }, [lines])

  const submit = (e: FormEvent) => {
    e.preventDefault()
    const out = run(input, navigate)
    const echo: Line = { t: 'in', v: input }
    setLines((prev) => (out === null ? [] : [...prev, echo, ...out]))
    if (input.trim()) setHistory((h) => [input, ...h])
    setHIdx(-1)
    setInput('')
  }

  const onKeyDown = (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'ArrowUp' && history.length) {
      e.preventDefault()
      const i = Math.min(hIdx + 1, history.length - 1)
      setHIdx(i)
      setInput(history[i])
    } else if (e.key === 'ArrowDown') {
      e.preventDefault()
      const i = hIdx - 1
      setHIdx(Math.max(i, -1))
      setInput(i >= 0 ? history[i] : '')
    }
  }

  return (
    <section className="section" id="shell">
      <header className="section__head">
        <h2>
          <span className="section__num">02</span> REMOTE_SHELL
        </h2>
      </header>

      <div className="term" onClick={() => inputRef.current?.focus()}>
        <div className="term__bar">
          <span className="term__lights"><i /><i /><i /></span>
          <span>guest@elsuizo:~</span>
          <span className="term__bar-dim">tty0</span>
        </div>
        <div className="term__screen" ref={screenRef} aria-live="polite">
          {lines.map((l, i) => (
            <div key={i} className={`term__line term__line--${l.t}`}>
              {l.t === 'in' && <span className="term__ps1">guest@elsuizo:~$ </span>}
              {l.v}
            </div>
          ))}
          <form onSubmit={submit} className="term__form">
            <label htmlFor="term-input" className="term__ps1">guest@elsuizo:~$&nbsp;</label>
            <input
              id="term-input"
              ref={inputRef}
              value={input}
              onChange={(e) => setInput(e.target.value)}
              onKeyDown={onKeyDown}
              autoComplete="off"
              spellCheck="false"
              aria-label="Comando de terminal"
            />
          </form>
        </div>
      </div>
    </section>
  )
}
