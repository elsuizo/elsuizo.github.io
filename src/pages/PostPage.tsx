import { useEffect } from 'react'
import { Link, useLocation } from 'react-router-dom'
import Markdown from 'react-markdown'
import remarkGfm from 'remark-gfm'
import rehypeRaw from 'rehype-raw'
import rehypeHighlight from 'rehype-highlight'
import remarkMath from 'remark-math'
import rehypeKatex from 'rehype-katex'
import 'katex/dist/katex.min.css'
import RobotField from '../components/RobotField'
import { findPost, formatDate, posts, resolveAsset } from '../posts'

export default function PostPage() {
  const { pathname } = useLocation()
  const post = findPost(decodeURIComponent(pathname))

  useEffect(() => {
    document.title = post ? `${post.title} | Martin Noblia` : 'Página no encontrada | Martin Noblia'
    return () => {
      document.title = 'Martin Noblia'
    }
  }, [post])

  if (!post) {
    return (
      <section className="page">
        <h1 className="page-title">Esta página no existe</h1>
        <p>
          La dirección <code>{pathname}</code> no corresponde a ningún escrito.{' '}
          <Link to="/">Volver al inicio</Link>.
        </p>
      </section>
    )
  }

  // Sub paginas del mismo post (ej. rust-principiante/tutorial1)
  const related = posts.filter((p) => p.dir === post.dir && p.slug !== post.slug)

  return (
    <article className="post">
      <header className="post-header">
        <h1>{post.title}</h1>
        <p className="post-meta">
          <time dateTime={post.date}>{formatDate(post.date)}</time>
          {post.tags.map((t) => (
            <Link key={t} to={`/tags/${t.toLowerCase()}/`} className="tag">
              {t}
            </Link>
          ))}
          <span>{post.minutes} min de lectura</span>
        </p>
      </header>
      <div className="prose">
        <Markdown
          remarkPlugins={[remarkGfm, remarkMath]}
          rehypePlugins={[rehypeRaw, rehypeKatex, [rehypeHighlight, { detect: false }]]}
          components={{
            // El titulo ya esta en el encabezado; un h1 dentro del cuerpo baja a h2
            h1: ({ node: _n, ...props }) => <h2 {...props} />,
            div: ({ node, ...props }) =>
              node?.properties?.dataRobot ? (
                <figure className="robot-figure">
                  <RobotField />
                  <figcaption>
                    El robot conoce su posición por <code>/odom</code> y el nodo marca el obstáculo más cercano
                    cuando entra en su radio.
                  </figcaption>
                </figure>
              ) : (
                <div {...props} />
              ),
            img: ({ node: _n, src = '', alt = '', ...props }) => (
              <img {...props} src={resolveAsset(post, String(src))} alt={alt} loading="lazy" />
            ),
            a: ({ node: _n, href = '', ...props }) =>
              /^https?:/.test(href) ? <a {...props} href={href} rel="noopener" /> : <a {...props} href={href} />,
          }}
        >
          {post.body}
        </Markdown>
      </div>
      {related.length > 0 && (
        <aside className="related">
          <h2>Sigue en</h2>
          <ul>
            {related.map((p) => (
              <li key={p.slug}>
                <Link to={`/${p.slug}/`}>{p.title}</Link>
              </li>
            ))}
          </ul>
        </aside>
      )}
      <p className="back">
        <Link to="/">Volver a todos los posts</Link>
      </p>
    </article>
  )
}
