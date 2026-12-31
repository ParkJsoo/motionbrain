export function time(at: number) {
  return new Date(at).toTimeString().slice(0, 8) + '.' + String(at % 1000).padStart(3, '0')
}

export function stamp(at: number, full = false) {
  const date = new Date(at)
  return full ? date.toLocaleDateString('sv-SE') + ' ' + time(at) : date.toTimeString().slice(0, 8)
}
