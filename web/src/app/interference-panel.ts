/* **The interference panel** (#539, #540): every pair of the solids shown checked for shared
 * material, where the drawing stands or over a parameter it declares, and what the check found —
 * the report `solventc --interference` prints, a row a finding, in the core's words.
 *
 * A row clicked selects its solids, shows the instant it was found at on the timeline, and marks
 * where the material is shared deepest with a ball of that depth.  Findings of a drawing since
 * changed stay, dimmed and saying so, until it is checked again. */
import { shownObjects } from '../core/mesh.js';
import type { InterferenceRow } from '../core/interference.js';
import { clock } from './build-bar.js';
import { InterferenceChecking, type CheckOf, type CheckWorker } from './interference.js';
import type { SketchView } from './view.js';

/** The ball marking a finding: at the deepest point the two share, as wide as they share there;
 *  none where nothing was read. */
export function markOf(r: InterferenceRow): { at: [number, number, number]; r: number } | null {
  return r.nearest?.deepest && r.depth ? { at: r.nearest.atA, r: r.depth / 2 } : null;
}

export class InterferencePanel {
  readonly check: InterferenceChecking;
  private readonly where = document.createElement('select');
  private readonly go = document.createElement('button');
  private readonly track = document.createElement('div');
  private readonly fill = document.createElement('span');
  private readonly doing = document.createElement('p');
  private readonly head = document.createElement('p');
  private readonly note = document.createElement('p');
  private readonly list = document.createElement('ol');
  /** The parameters the chooser was filled with, and the rows the list shows. */
  private filled: string | null = null;
  private listed: InterferenceRow[] | null = null;
  private picked: number | null = null;
  private ticking = 0;

  constructor(private readonly el: HTMLElement, private readonly view: SketchView,
              spawn?: () => CheckWorker) {
    this.check = spawn ? new InterferenceChecking(() => this.refresh(), spawn)
      : new InterferenceChecking(() => this.refresh());
    const header = document.createElement('header');
    this.where.setAttribute('aria-label', 'Where to check');
    this.go.type = 'button';
    this.go.addEventListener('click', () => {
      if (this.check.checking?.state === 'going') this.check.stop();
      else this.start();
    });
    const close = document.createElement('button');
    close.type = 'button';
    close.textContent = '×';
    close.title = 'Close';
    close.setAttribute('aria-label', 'Close the interference check');
    close.addEventListener('click', () => this.close());
    header.append(this.where, this.go, close);
    this.track.className = 'if-track';
    this.fill.className = 'if-fill';
    this.track.append(this.fill);
    this.head.className = 'if-head';
    this.head.setAttribute('role', 'status');
    this.note.className = 'if-note';
    el.replaceChildren(header, this.track, this.doing, this.head, this.note, this.list);
  }

  /** Open the panel and check where the chooser says. */
  open(): void {
    this.el.hidden = false;
    this.refresh();
    if (this.check.checking?.state !== 'going' && !this.check.isOf(this.now())) this.start();
  }

  close(): void {
    this.check.stop();
    this.el.hidden = true;
    this.view.setMark(null);
    clearInterval(this.ticking);
    this.ticking = 0;
  }

  /** The drawing as it now stands: what a check is of. */
  private now(): CheckOf {
    const shown = this.view.instant;
    return {
      text: this.view.doc.text, x: this.view.homeX(),
      stand: shown?.at != null ? { name: shown.name, at: shown.at } : null,
      solids: shownObjects(this.view.sketch),
    };
  }

  private start(): void {
    this.picked = null;
    this.view.setMark(null);
    this.check.start(this.now(), this.where.value || null);
  }

  /** Bring the panel up to the check and the drawing. */
  refresh(): void {
    if (this.el.hidden) return;
    const over = this.view.parameters().map((p) => p.name);
    if (this.filled !== over.join('\n')) {
      this.filled = over.join('\n');
      const was = this.where.value;
      this.where.replaceChildren(new Option('Where it stands', ''),
                                 ...over.map((n) => new Option(`Over ${n}`, n)));
      this.where.value = over.includes(was) ? was : '';
    }
    const c = this.check.checking;
    const going = c?.state === 'going';
    this.go.textContent = going ? 'Stop' : 'Check';
    this.where.disabled = going;
    this.track.hidden = !going;
    this.fill.style.width = `${100 * (c?.progress?.fraction ?? 0)}%`;
    this.doing.textContent = going
      ? `${c.progress?.doing ?? 'reading the drawing'} · ${clock(performance.now() - c.since)}` : '';
    if (going && !this.ticking) this.ticking = window.setInterval(() => this.refresh(), 500);
    if (!going) { clearInterval(this.ticking); this.ticking = 0; }

    const found = c?.found;
    // while it runs, the report's first line would call pairs not yet measured clear
    this.head.textContent = c?.state === 'done' ? found?.head ?? '' : '';
    this.head.className = `if-head ${found?.clear ? 'clear' : 'found'}`;
    const old = !!c && !this.check.isOf(this.now());
    this.el.classList.toggle('old', old);
    this.note.className = `if-note${c?.state === 'failed' ? ' failed' : ''}`;
    this.note.textContent = c?.state === 'failed' ? `not checked: ${c.error}`
      : c?.state === 'stopped' ? 'stopped before every pair was checked: what it had found'
        : old ? 'The drawing has changed since: check it again' : '';
    if (old && this.picked !== null) { this.picked = null; this.view.setMark(null); }
    this.show(found?.rows ?? []);
  }

  private show(rows: InterferenceRow[]): void {
    if (JSON.stringify(rows) !== JSON.stringify(this.listed)) {
      this.listed = rows;
      this.list.replaceChildren(...rows.map((r, i) => {
        const li = document.createElement('li');
        li.className = r.kind;
        const b = document.createElement('button');
        b.type = 'button';
        b.textContent = r.said;
        b.addEventListener('click', () => this.pick(i));
        li.append(b);
        return li;
      }));
    }
    this.list.querySelectorAll('button').forEach((b, i) =>
      b.setAttribute('aria-pressed', String(i === this.picked)));
  }

  /** Show finding `i` in the workspace: its instant, its solids selected, where it is marked. */
  pick(i: number): void {
    const r = this.listed?.[i];
    const over = this.check.checking?.over;
    if (!r || !this.check.isOf(this.now())) return;
    this.picked = i;
    if (over && r.at !== null) this.view.showInstant(over, r.at);
    this.view.pickSolids(r.solids.map((s) => this.view.solidPick(s)).filter((s) => s !== null));
    this.view.setMark(markOf(r));
    this.view.draw();
    this.refresh();
  }
}
