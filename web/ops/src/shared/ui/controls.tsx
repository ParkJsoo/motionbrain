import type { ComponentProps, ReactNode } from 'react'

type ButtonProps = ComponentProps<'button'> & {
  variant?: 'primary' | 'outline'
}

export function Button({ variant = 'outline', type = 'button', className, ...props }: ButtonProps) {
  return <button type={type} className={[variant, className].filter(Boolean).join(' ')} {...props} />
}

type FieldProps = Omit<ComponentProps<'input'>, 'type' | 'aria-label'> & {
  label: string
  type?: 'text' | 'password' | 'search'
}

export function TextField({ label, type = 'text', ...props }: FieldProps) {
  return <input className="textField" aria-label={label} type={type} {...props} />
}

export function Select({ label, ...props }: ComponentProps<'select'> & { label: string }) {
  return <select aria-label={label} {...props} />
}

export function PanelHeader({
  title,
  icon,
  children,
}: {
  title: ReactNode
  icon?: ReactNode
  children?: ReactNode
}) {
  return (
    <div className="panelTitle">
      <h3>
        {icon}
        {title}
      </h3>
      {children}
    </div>
  )
}

export function EmptyState({ children }: { children: ReactNode }) {
  return <output className="empty">{children}</output>
}
