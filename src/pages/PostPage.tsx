import { useEffect } from 'react'
import { Link, useLocation } from 'react-router-dom'
import Markdown from '../components/Markdown'
import { findPost, posts, postPath } from '../posts'

export default function PostPage() {
  const { pathname } = useLocation()
  const post = findPost(pathname)

  useEffect(() => {
    document.title = post ? `${post.title} // ELSUIZO` : '404 // ELSUIZO'
  }, [post])

  if (!post) {
    return (
      <section className="section notfound">
        <h1 className="glitch" data-text="404">404</h1>
        <p className="term__line--err">ERR: el sector "{pathname}" no existe en esta red.</p>
        <Link className="btn btn--primary" to="/"><span>Volver al nodo</span></Link>
      </section>
    )
  }

  const i = posts.indexOf(post)
  const newer = posts[i - 1]
  const older = posts[i + 1]

  return (
    <article className="section post">
      <Link to="/#logs" className="post__back">&lt; /logs</Link>
      <header className="post__head">
        <time className="log__date" dateTime={post.date}>{post.date.replaceAll('-', '.')}</time>
        <h1 className="post__title">{post.title}</h1>
        <div className="log__tags">
          {post.tags.map((t) => (
            <Link key={t} to={`/tags/${t.toLowerCase()}/`} className={`tag ${t === 'ROS' ? 'tag--cyan' : 'tag--pink'}`}>
              {t}
            </Link>
          ))}
        </div>
      </header>

      <Markdown post={post} />

      <nav className="post__nav">
        {older ? <Link to={postPath(older)}>&lt; {older.title}</Link> : <span />}
        {newer ? <Link to={postPath(newer)}>{newer.title} &gt;</Link> : <span />}
      </nav>
    </article>
  )
}
