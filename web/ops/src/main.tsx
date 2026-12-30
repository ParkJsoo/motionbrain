import { createRoot } from 'react-dom/client'
import { Orbit } from 'lucide-react'
import './styles.css'
import { Manual } from './Manual'

async function start() {
  let available = false
  try {
    const response = await fetch('/manual', {
      method: 'HEAD', cache: 'no-store', redirect: 'error', signal: AbortSignal.timeout(3000),
    })
    available = response.status === 204
  } catch {
    // The disconnected dashboard must remain usable when the gateway is down.
  }
  createRoot(document.getElementById('root')!).render(
    <div className="manualShell">
      <header>
        <div className="brand"><Orbit size={24}/>MotionBrain</div>
        <h1>로봇팔 관제</h1>
      </header>
      <main><Manual available={available}/></main>
    </div>,
  )
}

if (location.hash) history.replaceState(null, '', location.pathname)
void start()
