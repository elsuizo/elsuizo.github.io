import { useEffect } from 'react'
import { useLocation } from 'react-router-dom'
import PostList from '../components/PostList'
import { posts } from '../posts'

// Proyectos propios. Agregá aca los que quieras mostrar.
const projects = [
  {
    name: 'ros-project-generator',
    url: 'https://crates.io/crates/ros-project-generator',
    description: 'Genera nodos de ROS escritos en Rust que compilan con catkin como cualquier otro paquete.',
  },
]

export default function Home() {
  const { hash } = useLocation()
  useEffect(() => {
    if (hash) document.getElementById(hash.slice(1))?.scrollIntoView()
  }, [hash])

  // En la home solo listamos posts principales, no sus sub paginas
  const main = posts.filter((p) => p.slug === p.dir)

  return (
    <>
      <section className="hero">
        <h1 className="glitch" data-text="Soy Martin Noblia, Ingeniero en Control e ingeniero en Software.">
          Soy Martin Noblia, Ingeniero en Control e ingeniero en Software.
        </h1>
        <p className="lede">
          En esta página vas a encontrar varios de mis trabajos realizados junto con información que considero valiosa.
        </p>
      </section>

      <section id="posts" className="section">
        <h2>Posts</h2>
        <PostList posts={main} />
      </section>

      <section className="section">
        <h2>Proyectos</h2>
        <ul className="projects">
          {projects.map((p) => (
            <li key={p.name}>
              <a href={p.url}>
                <code>{p.name}</code>
              </a>
              <p>{p.description}</p>
            </li>
          ))}
        </ul>
        <p className="more">
          El resto de mi código está en <a href="https://github.com/elsuizo">github.com/elsuizo</a>.
        </p>
      </section>
    </>
  )
}
