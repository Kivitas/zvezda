import type { ReactNode } from 'react';

export function Panel(props: { title: string; aside?: ReactNode; className?: string; children: ReactNode }) {
  return (
    <section className={`panel ${props.className ?? ''}`}>
      <header className="panel-head">
        <h2>{props.title}</h2>
        {props.aside}
      </header>
      <div className="panel-body">{props.children}</div>
    </section>
  );
}

export function Tabs<T extends string>(props: { value: T; options: [NoInfer<T>, string][]; onChange(v: NoInfer<T>): void }) {
  return (
    <div className="tabs" role="tablist">
      {props.options.map(([v, label]) => (
        <button key={v} role="tab" aria-selected={v === props.value} onClick={() => props.onChange(v)}>
          {label}
        </button>
      ))}
    </div>
  );
}
