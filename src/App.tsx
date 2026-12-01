import { useEffect } from 'react'
import { Link, Route, Routes, useLocation } from 'react-router-dom'
import Home from './pages/Home'
import PostPage from './pages/PostPage'
import TagPage from './pages/TagPage'

export default function App() {
  const { pathname } = useLocation()
  useEffect(() => {
    window.scrollTo(0, 0)
  }, [pathname])

  return (
    <>
      <header className="site-header">
        <Link to="/" className="wordmark">
          Martin Noblia
        </Link>
        <nav>
          <Link to="/#escritos">Escritos</Link>
          <a href="https://github.com/elsuizo">GitHub</a>
        </nav>
      </header>
      <main>
        <Routes>
          <Route path="/" element={<Home />} />
          <Route path="/tags/:tag" element={<TagPage />} />
          <Route path="*" element={<PostPage />} />
        </Routes>
      </main>
      <footer className="site-footer">
        <p>
          Hecho con React. El código está en{' '}
          <a href="https://github.com/elsuizo/elsuizo.github.io">github.com/elsuizo/elsuizo.github.io</a>.
        </p>
      </footer>
    </>
  )
}
