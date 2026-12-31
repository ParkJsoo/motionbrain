import { createRoot } from 'react-dom/client'
import './styles.css'
import { Console } from './app/Console'
import './platform.css'

if (location.hash) history.replaceState(null, '', location.pathname)
createRoot(document.getElementById('root')!).render(<Console/>)
