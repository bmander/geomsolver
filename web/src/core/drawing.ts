/** Solvent Drawing binding. Parsing, solving, reference checks, and rendering stay in Rust. */
import { core, takeJson, withBuf, withJson, withStr } from './wasm.js';
import { coloured, type Run } from './program.js';

export interface DrawingBundle { source: string; files: Record<string, string> }

export interface DrawingInfo { models: string[]; imports: string[]; sheets: string[] }
export function info(text: string): DrawingInfo {
  const result = withStr(text, (p, n) => takeJson<DrawingInfo & { error?: string }>(core().gcs_drawing_info(p, n)));
  if (!result || result.error) throw new Error(result?.error ?? 'Could not read drawing');
  return result;
}

/** Replace the optional objects of the active example drawing. */
export function drawingObjects(objects: Map<string, Uint8Array>): void {
  core().gcs_drawing_object(0, 0, 0, 0);
  for (const [path, bytes] of objects) {
    withStr(path, (p, n) => withBuf(bytes.length, 1, data => {
      data.set(bytes);
      core().gcs_drawing_object(p, n, data.ptr, bytes.length);
    }));
  }
}

/** What a sheet is told though it is drawn: a view running off its paper. */
export interface DrawingWarning { code: string; message: string; offset: number }
export interface Rendered { svg: string; warnings: DrawingWarning[] }

export function render(text: string, source: string, files: Record<string, string>, sheet?: string): string {
  return renderSheet(text, source, files, sheet).svg;
}

export function renderSheet(text: string, source: string, files: Record<string, string>,
  sheet?: string): Rendered {
  const result = withJson({ text, source, files, sheet }, (p, n) =>
    takeJson<Partial<Rendered> & { error?: string }>(core().gcs_drawing_svg(p, n)));
  if (!result?.svg) throw new Error(result?.error ?? 'Could not render drawing');
  return { svg: result.svg, warnings: result.warnings ?? [] };
}

/** Colour a drawing: the drawing lexer's own scan, as `program.highlight` is the parser's. */
export function highlight(text: string): Run[] {
  return coloured(text, (p, n) => core().gcs_drawing_highlight(p, n));
}
