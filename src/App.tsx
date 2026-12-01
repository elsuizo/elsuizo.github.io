import { lazy, Suspense, useEffect } from 'react'
import { Route, Routes, useLocation } from 'react-router-dom'
import HudBar from './components/HudBar'
import Home from './pages/Home'
import { AUTHOR } from './site'

// markdown + KaTeX + highlight.js son pesados: se cargan solo al abrir un post
const PostPage = lazy(() => import('./pages/PostPage'))

/** Al cambiar de ruta: ir al #ancla si hay, si no arriba de todo. */
function ScrollManager() {
  const { pathname, hash } = useLocation()
  useEffect(() => {
    if (hash) document.getElementById(decodeURIComponent(hash.slice(1)))?.scrollIntoView()
    else window.scrollTo(0, 0)
  }, [pathname, hash])
  return null
}

export default function App() {
  return (
    <>
      <div className="fx-scanlines" aria-hidden="true" />
      <div className="fx-noise" aria-hidden="true" />
      <ScrollManager />
      <HudBar />
      <main>
        <Routes>
          <Route path="/" element={<Home />} />
          <Route path="/tags/:tag/" element={<Home />} />
          <Route
            path="*"
            element={
              <Suspense fallback={<p className="section loading">cargando datos<span className="caret">_</span></p>}>
                <PostPage />
              </Suspense>
            }
          />
        </Routes>
      </main>
      <footer className="footer">
        <span>© {new Date().getFullYear()} {AUTHOR.toUpperCase()}</span>
        <span className="footer__sep">//</span>
        <span>compilado con React + cafeína</span>
        <span className="footer__sep">//</span>
        <span className="blink">▮</span>
      </footer>
    </>
  )
}
