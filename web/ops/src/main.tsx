import { createRoot } from 'react-dom/client'
import './shared/styles/tokens.css'
import './styles.css'
import './shared/ui/controls.css'
import { Console } from './app/Console'
import './platform.css'

if (location.hash) history.replaceState(null, '', location.pathname)
const root = document.getElementById('root')
if (!root) throw new Error('관제 화면을 표시할 수 없습니다.')
createRoot(root).render(<Console />)
