import { Link, useNavigate } from 'react-router-dom'
import { allTags, posts, postPath } from '../posts'

export default function Logs({ tag }: { tag?: string }) {
  const navigate = useNavigate()
  const active = allTags.find((t) => t.toLowerCase() === tag?.toLowerCase()) ?? 'ALL'
  const visible = active === 'ALL' ? posts : posts.filter((p) => p.tags.includes(active))

  const select = (t: string) =>
    navigate(t === 'ALL' ? '/#logs' : `/tags/${t.toLowerCase()}/#logs`, { preventScrollReset: true })

  return (
    <section className="section" id="logs">
      <header className="section__head">
        <h2>
          <span className="section__num">01</span> DATA_LOGS
        </h2>
        <div className="filters" role="group" aria-label="Filtrar por tag">
          {['ALL', ...allTags].map((t) => (
            <button
              key={t}
              className={`chip ${active === t ? 'chip--on' : ''}`}
              aria-pressed={active === t}
              onClick={() => select(t)}
            >
              {t}
            </button>
          ))}
        </div>
      </header>

      <ol className="logs">
        {visible.map((p, idx) => (
          <li key={p.slug} className="log" style={{ '--d': `${idx * 70}ms` } as React.CSSProperties}>
            <Link to={postPath(p)} className="log__link">
              <span className="log__id">#{String(posts.length - posts.indexOf(p)).padStart(3, '0')}</span>
              <div className="log__body">
                <time className="log__date" dateTime={p.date}>{p.date.replaceAll('-', '.')}</time>
                <h3 className="log__title">{p.title}</h3>
                {p.description && <p className="log__blurb">{p.description}</p>}
                <div className="log__tags">
                  {p.tags.map((t) => (
                    <span key={t} className={`tag ${t === 'ROS' ? 'tag--cyan' : 'tag--pink'}`}>{t}</span>
                  ))}
                </div>
              </div>
              <span className="log__arrow" aria-hidden="true">↗</span>
            </Link>
          </li>
        ))}
      </ol>
    </section>
  )
}
