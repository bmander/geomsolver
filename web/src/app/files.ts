/* What Save writes and Open reads: the document's own text (#6).  The JSON of the sketch it came
 * to is no document — it holds no comment, no component and no curve family, so a drawing saved
 * as it did not open again — and is read only where a file of the old format is imported. */
import * as io from '../core/io.js';
import type { SketchView } from './view.js';

/** The file a document of no project is saved as: its source as written, or `draft`, the panel's
 *  text where it is being typed and may not elaborate yet. */
export function savedFile(view: Pick<SketchView, 'source'>, draft?: string): [string, string] {
  return ['sketch.sv', draft ?? view.source];
}

/** Make a file's text the document; false where it cannot be read, the drawing left as it was. */
export function openedFile(view: Pick<SketchView, 'load'>, text: string): boolean {
  return view.load(text);
}

/** Adopt a sketch saved as JSON, lifted into the program it is written as.  Throws where it holds
 *  no sketch, the drawing left as it was. */
export function importedJson(view: Pick<SketchView, 'setSketch'>, text: string): void {
  view.setSketch(io.loads(text));
}
