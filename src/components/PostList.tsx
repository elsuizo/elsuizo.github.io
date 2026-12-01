import { Link } from 'react-router-dom'
import { formatDate, type Post } from '../posts'

export default function PostList({ posts }: { posts: Post[] }) {
  return (
    <ol className="post-list">
      {posts.map((p) => (
        <li key={p.slug}>
          <time dateTime={p.date}>{formatDate(p.date)}</time>
          <Link to={`/${p.slug}/`} className="post-title">
            {p.title}
          </Link>
          <span className="post-meta">
            {p.tags.map((t) => (
              <Link key={t} to={`/tags/${t.toLowerCase()}/`} className="tag">
                {t}
              </Link>
            ))}
            <span>{p.minutes} min</span>
          </span>
        </li>
      ))}
    </ol>
  )
}
