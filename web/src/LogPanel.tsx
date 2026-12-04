import { useTranslation } from './language';
import { useState } from 'react';
import { ChevronDown, ChevronUp, Trash2 } from 'lucide-react';
import { Button } from './ui';
import type { LogEntry } from './activityLog';

export function LogPanel({ entries, onClear }: { entries: LogEntry[]; onClear: () => void }) {
  const t = useTranslation();
  const [expanded, setExpanded] = useState(false);
  return <section className={`log-panel ${expanded ? 'expanded' : ''}`} aria-label={t("Activity log")}>
    <header className="log-header"><h2>{t("LOG")}</h2><div className="panel-tools">
      <Button variant="ghost" className="icon" aria-label={t("Clear log")} title={t("Clear log")} disabled={!entries.length} onClick={onClear}><Trash2 size={13} /></Button>
      <Button variant="ghost" className="icon" aria-label={expanded ? t("Collapse log") : t("Expand log")} title={expanded ? t("Collapse log") : t("Expand log")}
        aria-expanded={expanded} aria-controls="activity-log" onClick={() => setExpanded(value => !value)}>{expanded ? <ChevronUp size={15} /> : <ChevronDown size={15} />}</Button>
    </div></header>
    <div id="activity-log" className="log-entries" role="log" aria-label={t("Activity messages")} aria-live="polite" tabIndex={0}>
      {entries.length ? [...entries].reverse().map(entry => <div key={entry.id} className={`log-entry ${entry.level}`}>
        <time dateTime={new Date(entry.time).toISOString()}>{new Date(entry.time).toLocaleTimeString([], { hour12: false })}</time>
        <span className="log-source">{t(entry.source)}</span><span className="log-message">{entry.level === 'error' && <span className="sr-only">{t("Error:")} </span>}{t(entry.message)}{entry.repeats > 1 && <small> ×{entry.repeats}</small>}</span>
      </div>) : <span className="log-empty">{t("No activity yet")}</span>}
    </div>
  </section>;
}
