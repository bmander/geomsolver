/* **The plane strip**: while the drawing is held to a plane (`SketchView.heldTo`, a right-click's
 * Constrain to plane), a strip in the viewport's top middle saying which — everything drawn is
 * drawn in it, written in its `in P { … }` block — and × to let it go.  View state, as the section
 * is: nothing here is written to the document. */
import type { SketchView } from './view.js';

export class PlaneBar {
  private readonly name = document.createElement('span');

  constructor(readonly el: HTMLElement, readonly view: SketchView) {
    const lead = document.createElement('span');
    lead.textContent = 'Drawing on';
    this.name.className = 'pb-name';
    const close = document.createElement('button');
    close.textContent = '×';
    close.title = 'Stop constraining to the plane: draw in space again';
    close.setAttribute('aria-label', 'Stop constraining to the plane');
    close.addEventListener('click', () => this.view.holdTo(null));
    el.replaceChildren(lead, this.name, close);
  }

  /** Bring the strip up to the plane held to: shown only while there is one. */
  refresh(): void {
    const name = this.view.heldTo;
    this.el.hidden = name === null;
    this.name.textContent = name ?? '';
    this.el.title = name === null ? ''
      : `Everything drawn is drawn in ${name}, written in its block`;
  }
}
