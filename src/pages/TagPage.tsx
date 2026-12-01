import { Link, useParams } from 'react-router-dom'
import PostList from '../components/PostList'
import { posts } from '../posts'

export default function TagPage() {
  const { tag = '' } = useParams()
  const tagged = posts.filter((p) => p.tags.some((t) => t.toLowerCase() === tag.toLowerCase()))
  const name = tagged[0]?.tags.find((t) => t.toLowerCase() === tag.toLowerCase()) ?? tag

  return (
    <section className="page">
      <h1 className="page-title">Escritos sobre {name}</h1>
      {tagged.length ? (
        <PostList posts={tagged} />
      ) : (
        <p>
          No hay escritos con la etiqueta “{tag}”. <Link to="/">Ver todos los escritos</Link>.
        </p>
      )}
    </section>
  )
}
