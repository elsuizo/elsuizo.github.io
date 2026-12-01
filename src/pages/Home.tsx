import { useEffect } from 'react'
import { useParams } from 'react-router-dom'
import Hero from '../components/Hero'
import Logs from '../components/Logs'
import Terminal from '../components/Terminal'
import { AUTHOR } from '../site'

export default function Home() {
  const { tag } = useParams()
  useEffect(() => {
    document.title = tag ? `#${tag} // ELSUIZO` : `ELSUIZO // ${AUTHOR}`
  }, [tag])

  return (
    <>
      <Hero />
      <Logs tag={tag} />
      <Terminal />
    </>
  )
}
