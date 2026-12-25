import type { ReactNode } from 'react';

interface SectionHeadProps {
  index: string;
  title: string;
  meta?: ReactNode;
  id?: string;
}

export function SectionHead({ index, title, meta, id }: SectionHeadProps) {
  return (
    <div className="section-head">
      <div className="section-title">
        <span className="section-index" aria-hidden="true">
          {index}
        </span>
        <h2 className="section-heading" id={id}>
          {title}
        </h2>
      </div>
      {meta ? <div className="section-meta">{meta}</div> : null}
    </div>
  );
}
