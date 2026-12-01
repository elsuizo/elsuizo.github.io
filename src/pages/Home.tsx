import { useEffect } from 'react'
import { Link, useLocation } from 'react-router-dom'
import RobotField from '../components/RobotField'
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
        <h1 className="glitch" data-text="Rust para robots, contado en castellano.">
          Rust para robots, contado en castellano.
        </h1>
        <p className="lede">
          Soy Martin Noblia, elsuizo en internet. Acá junto tutoriales, snippets y experimentos con Rust y ROS.
        </p>
        <figure>
          <RobotField />
          <figcaption>
            El robot marca cada obstáculo que entra en su radio, como en el{' '}
            <Link to="/ros-rust-monitor-obstaculos/">monitor de obstáculos con ROS y Rust</Link>.
          </figcaption>
        </figure>
      </section>

      <section id="escritos" className="section">
        <h2>Escritos</h2>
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
