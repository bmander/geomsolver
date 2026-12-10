#!/usr/bin/env python3
"""The B-rep kernel's public surface (rust/cad-kernel), one line an item.

Every item a stranger can name from `cad_kernel` and build on, as rustdoc documents it: a
function and its signature, a type and its public fields or variants, the methods of its inherent
impls and the traits it implements, a trait and its items.  What `#[doc(hidden)]` keeps out of the
documentation (the module tree the solver and the crate's own suite reach into) is no part of it.
Its contract (rust/cad-kernel/contract/kernel.md) says why the list is written down.

    cad-kernel-api.py           print the surface
    cad-kernel-api.py --write   write it to rust/cad-kernel/api.txt
    cad-kernel-api.py --check   fail, with the difference, where api.txt is not the surface

It reads rustdoc's JSON, which a stable toolchain writes with RUSTC_BOOTSTRAP set; nothing but
Python's standard library and cargo.
"""
import json, os, re, subprocess, sys, difflib, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
CRATE = os.path.join(REPO, 'rust', 'cad-kernel')
LISTED = os.path.join(CRATE, 'api.txt')


# The crates whose documentation is read: the kernel, and its numerical ground, a crate of its own
# (rust/cad-util) whose items the kernel's root re-exports and so are the kernel's surface too.
CRATES = ('cad-kernel', 'cad-util')


def rustdoc_json(target_dir):
    # hidden items too: rustdoc's JSON drops an item of a hidden module even where the root
    # re-exports it, so the walk below reads them all and leaves out what is hidden itself
    env = dict(os.environ, RUSTC_BOOTSTRAP='1',
               RUSTDOCFLAGS='-Z unstable-options --output-format json --document-hidden-items')
    args = [a for c in CRATES for a in ('-p', c)]
    subprocess.run(['cargo', 'doc', '--manifest-path', os.path.join(REPO, 'rust', 'Cargo.toml'),
                    *args, '--no-deps', '--locked', '--quiet',
                    '--target-dir', target_dir], env=env, check=True)
    docs = {}
    for c in CRATES:
        with open(os.path.join(target_dir, 'doc', c.replace('-', '_') + '.json')) as f:
            docs[c.replace('-', '_')] = json.load(f)
    return docs


def hidden(item):
    """Whether `#[doc(hidden)]` keeps the item out of the documentation (rustdoc writes an
    attribute as its text, or as a tagged value holding it)."""
    return any('doc(hidden)' in json.dumps(a).replace(' ', '') for a in item.get('attrs', []))


def one(x):
    """A tagged value as rustdoc writes one: `{"tag": value}`, or the bare tag."""
    if isinstance(x, dict):
        (k, v), = x.items()
        return k, v
    return x, None


class Surface:
    def __init__(self, doc, docs=None, lines=None, done=None):
        self.doc = doc
        self.index = doc['index']
        self.docs = docs or {}
        self.lines = set() if lines is None else lines
        self.done = set() if done is None else done

    def item(self, i):
        return self.index.get(str(i))

    def naming(self, i):
        """The impls of this crate whose type or trait names the item `i`, as rustdoc lists them
        under a type of the crate's own."""
        pat = re.compile(r'"id": %d\b' % i)
        out = []
        for j, it in self.index.items():
            v = it['inner'].get('impl') if isinstance(it.get('inner'), dict) else None
            if v and pat.search(json.dumps(v.get('for')) + json.dumps(v.get('trait'))):
                out.append(int(j))
        return out

    def foreign(self, i):
        """An item another crate read here defines, re-exported by this one: its own crate's
        surface (sharing what is written) and the item there, found by its path; else None."""
        summary = self.doc.get('paths', {}).get(str(i))
        if not summary or summary['crate_id'] == 0:
            return None
        crate = summary['path'][0]
        other = self.docs.get(crate)
        if other is None:
            return None
        for j, s in other['paths'].items():
            if s['crate_id'] == 0 and s['path'] == summary['path'] and s['kind'] == summary['kind']:
                it = other['index'].get(j)
                if it is not None:
                    return Surface(other, self.docs, self.lines, self.done), it
        return None

    # ---- types and signatures, written as the source would write them, by the last name of
    # each path: the surface is what a caller names, not where it is defined
    def ty(self, t):
        if t is None:
            return '()'
        (k, v), = t.items()
        if k == 'resolved_path':
            return self.path(v)
        if k == 'generic':
            return v
        if k == 'primitive':
            return v
        if k == 'tuple':
            return '(' + ', '.join(self.ty(x) for x in v) + (',)' if len(v) == 1 else ')')
        if k == 'slice':
            return '[' + self.ty(v) + ']'
        if k == 'array':
            return '[' + self.ty(v['type']) + '; ' + v['len'] + ']'
        if k == 'borrowed_ref':
            lt = (v.get('lifetime') + ' ') if v.get('lifetime') else ''
            return '&' + lt + ('mut ' if v.get('is_mutable') else '') + self.ty(v['type'])
        if k == 'raw_pointer':
            return '*' + ('mut ' if v.get('is_mutable') else 'const ') + self.ty(v['type'])
        if k == 'impl_trait':
            return 'impl ' + ' + '.join(self.bound(b) for b in v)
        if k == 'dyn_trait':
            s = ' + '.join(self.poly(p) for p in v['traits'])
            if v.get('lifetime'):
                s += ' + ' + v['lifetime']
            return 'dyn ' + s
        if k == 'function_pointer':
            return self.fnptr(v)
        if k == 'qualified_path':
            tr = self.path(v['trait']) if v.get('trait') else ''
            return '<' + self.ty(v['self_type']) + (' as ' + tr if tr else '') + '>::' + v['name']
        if k == 'infer':
            return '_'
        if k == 'pat':
            return self.ty(v['type'])
        raise SystemExit('cad-kernel-api: a type rustdoc wrote as %r is not read here' % k)

    def path(self, p):
        name = p['path'].split('::')[-1]
        return name + self.args(p.get('args'))

    def args(self, a):
        if not a:
            return ''
        (k, v), = a.items()
        if k == 'angle_bracketed':
            parts = []
            for x in v['args']:
                (ak, av), = x.items() if isinstance(x, dict) else (('lifetime', x),)
                if ak == 'type':
                    parts.append(self.ty(av))
                elif ak == 'lifetime':
                    parts.append(av)
                elif ak == 'const':
                    parts.append(av.get('expr', '_'))
                else:
                    parts.append('_')
            for c in v.get('constraints', v.get('bindings', [])):
                b = c.get('binding') or {}
                if 'equality' in b:
                    (_, tv), = b['equality'].items()
                    parts.append(c['name'] + ' = ' + self.ty(tv))
                else:
                    bounds = b.get('constraint', [])
                    parts.append(c['name'] + ': ' + ' + '.join(self.bound(x) for x in bounds))
            return '<' + ', '.join(parts) + '>' if parts else ''
        if k == 'parenthesized':
            out = ' -> ' + self.ty(v['output']) if v.get('output') else ''
            return '(' + ', '.join(self.ty(x) for x in v['inputs']) + ')' + out
        return ''

    def poly(self, p):
        hr = ''
        if p.get('generic_params'):
            hr = 'for<' + ', '.join(g['name'] for g in p['generic_params']) + '> '
        return hr + self.path(p['trait'])

    def bound(self, b):
        (k, v), = b.items()
        if k == 'trait_bound':
            m = {'maybe': '?', 'maybe_const': '~const '}.get(v.get('modifier'), '')
            hr = ''
            if v.get('generic_params'):
                hr = 'for<' + ', '.join(g['name'] for g in v['generic_params']) + '> '
            return m + hr + self.path(v['trait'])
        if k == 'outlives':
            return v
        return '_'

    def fnptr(self, v):
        sig = v['sig']
        ins = ', '.join(self.ty(t) for _, t in sig['inputs'])
        out = sig.get('output')
        return 'fn(' + ins + ')' + (' -> ' + self.ty(out) if out else '')

    def generics(self, g):
        ps = []
        for p in g.get('params', []):
            (k, v), = p['kind'].items()
            if k == 'type':
                if v.get('is_synthetic'):
                    continue
                bs = v.get('bounds', [])
                ps.append(p['name'] + (': ' + ' + '.join(self.bound(b) for b in bs) if bs else ''))
            elif k == 'const':
                ps.append('const ' + p['name'] + ': ' + self.ty(v['type']))
            else:
                ps.append(p['name'])
        s = '<' + ', '.join(ps) + '>' if ps else ''
        ws = []
        for w in g.get('where_predicates', []):
            (k, v), = w.items()
            if k == 'bound_predicate':
                bs = ' + '.join(self.bound(b) for b in v['bounds'])
                ws.append(self.ty(v['type']) + ': ' + bs)
            elif k == 'lifetime_predicate':
                ws.append(v['lifetime'] + ': ' + ' + '.join(v['outlives']))
            elif k == 'eq_predicate':
                ws.append('_ = _')
        return s, (' where ' + ', '.join(ws) if ws else '')

    def receiver(self, t):
        if t == {'generic': 'Self'}:
            return 'self'
        r = t.get('borrowed_ref')
        if r and r['type'] == {'generic': 'Self'}:
            lt = (r.get('lifetime') + ' ') if r.get('lifetime') else ''
            return '&' + lt + ('mut ' if r.get('is_mutable') else '') + 'self'
        return 'self: ' + self.ty(t)

    def fn(self, path, f):
        sig = f['sig']
        g, w = self.generics(f['generics'])
        ins = []
        for name, t in sig['inputs']:
            ins.append(self.receiver(t) if name == 'self' else name + ': ' + self.ty(t))
        out = sig.get('output')
        h = f.get('header', {})
        pre = ('const ' if h.get('is_const') else '') + ('unsafe ' if h.get('is_unsafe') else '')
        return pre + 'fn ' + path + g + '(' + ', '.join(ins) + ')' + \
            (' -> ' + self.ty(out) if out else '') + w

    # ---- the walk from the root
    def module(self, m, prefix):
        for i in m['inner']['module']['items']:
            it = self.item(i)
            if it is None or hidden(it):
                continue
            k = next(iter(it['inner']))
            if k == 'use':
                u = it['inner']['use']
                target = self.item(u['id']) if u.get('id') is not None else None
                if target is None and u.get('id') is not None:
                    found = self.foreign(u['id'])
                    if found is not None:
                        there, target = found
                        if hidden(target):
                            continue
                        if u['is_glob'] and 'module' in target['inner']:
                            there.module(target, prefix)
                        elif not u['is_glob']:
                            there.emit(target, prefix + u['name'])
                            # and the impls this crate writes on it, which only its documentation has
                            self.impls(prefix + u['name'], self.naming(u['id']))
                        continue
                if target is not None and hidden(target):
                    continue
                if u['is_glob']:
                    if target and 'module' in target['inner']:
                        self.module(target, prefix)
                    else:
                        self.lines.add('use ' + prefix + '* = ' + u['source'])
                elif target is None:
                    self.lines.add('use ' + prefix + u['name'] + ' = ' + u['source'])
                else:
                    self.emit(target, prefix + u['name'])
            else:
                self.emit(it, prefix + (it['name'] or ''))

    def emit(self, it, path):
        if (it['id'], path) in self.done:
            return
        self.done.add((it['id'], path))
        (k, v), = it['inner'].items()
        add = self.lines.add
        if k == 'module':
            add('mod ' + path)
            self.module(it, path + '::')
        elif k == 'function':
            add(self.fn(path, v))
        elif k in ('struct', 'enum', 'union'):
            g, w = self.generics(v['generics'])
            add(k + ' ' + path + g + w)
            if k == 'struct':
                sk, sv = one(v['kind'])
                fields = sv if sk == 'tuple' else (sv['fields'] if sk == 'plain' else [])
                for n, fid in enumerate(fields):
                    if fid is None:
                        continue
                    f = self.item(fid)
                    if f and not hidden(f):
                        add('field ' + path + '.' + (f['name'] if sk == 'plain' else str(n)) +
                            ': ' + self.ty(f['inner']['struct_field']))
                if sk == 'plain' and sv.get('has_stripped_fields'):
                    add('field ' + path + '.. (private fields)')
            if k == 'enum':
                for vid in v['variants']:
                    var = self.item(vid)
                    if hidden(var):
                        continue
                    add('variant ' + path + '::' + var['name'] +
                        self.variant(var['inner']['variant']))
            self.impls(path, v.get('impls', []))
        elif k == 'trait':
            g, w = self.generics(v['generics'])
            bs = v.get('bounds', [])
            sup = ': ' + ' + '.join(self.bound(b) for b in bs) if bs else ''
            add('trait ' + path + g + sup + w)
            for i in v['items']:
                self.member(path, self.item(i), True)
        elif k == 'constant':
            add('const ' + path + ': ' + self.ty(v['type']))
        elif k == 'static':
            add('static ' + path + ': ' + self.ty(v['type']))
        elif k == 'type_alias':
            g, w = self.generics(v['generics'])
            add('type ' + path + g + ' = ' + self.ty(v['type']) + w)
        elif k == 'macro':
            add('macro ' + path + '!')
        else:
            add(k + ' ' + path)

    def variant(self, v):
        k, x = one(v['kind'])
        if k == 'tuple':
            return '(' + ', '.join(self.ty(self.item(f)['inner']['struct_field']) if f is not None
                                   else '_' for f in x) + ')'
        if k == 'struct':
            fields = [self.item(f) for f in x['fields']]
            return ' { ' + ', '.join(f['name'] + ': ' + self.ty(f['inner']['struct_field'])
                                    for f in fields) + ' }'
        return ''

    def member(self, path, m, all_of_it):
        if m is None or hidden(m) or (not all_of_it and m['visibility'] != 'public'):
            return
        (k, v), = m['inner'].items()
        p = path + '::' + m['name']
        if k == 'function':
            self.lines.add(self.fn(p, v))
        elif k == 'assoc_const':
            self.lines.add('const ' + p + ': ' + self.ty(v['type']))
        elif k == 'assoc_type':
            self.lines.add('type ' + p)

    def impls(self, path, ids):
        for i in ids:
            im = self.item(i)
            if im is None or hidden(im):
                continue
            v = im['inner']['impl']
            if v.get('is_synthetic') or v.get('blanket_impl'):
                continue
            g, w = self.generics(v['generics'])
            if v.get('trait'):
                neg = '!' if v.get('is_negative') else ''
                name = path.split('::')[-1]
                ty = self.ty(v['for'])
                if ty.startswith(name):
                    ty = path + ty[len(name):]
                self.lines.add('impl' + g + ' ' + neg + self.path(v['trait']) + ' for ' + ty + w)
            else:
                for m in v['items']:
                    self.member(path, self.item(m), False)


def surface():
    with tempfile.TemporaryDirectory() as t:
        target = os.environ.get('CAD_KERNEL_API_TARGET') or t
        docs = rustdoc_json(target)
    doc = docs['cad_kernel']
    s = Surface(doc, docs)
    root = s.item(doc['root'])
    s.module(root, 'cad_kernel::')
    return sorted(s.lines)


def main():
    lines = [l + '\n' for l in surface()]
    head = ['# The public surface of cad-kernel, one item a line: what scripts/cad-kernel-api.py\n',
            '# reads of the crate\'s documentation.  CI fails where this is not the surface, so\n',
            '# a new `pub` is a decision made here, and a release that changes no line is a\n',
            '# patch.\n']
    arg = sys.argv[1] if len(sys.argv) > 1 else ''
    if arg == '--write':
        with open(LISTED, 'w') as f:
            f.writelines(head + lines)
    elif arg == '--check':
        with open(LISTED) as f:
            listed = [l for l in f if not l.startswith('#')]
        if listed != lines:
            sys.stdout.writelines(difflib.unified_diff(listed, lines, 'api.txt', 'the surface'))
            print('cad-kernel-api: the public surface is not rust/cad-kernel/api.txt; if the change'
                  ' is meant, run scripts/cad-kernel-api.py --write', file=sys.stderr)
            sys.exit(1)
    else:
        sys.stdout.writelines(lines)


if __name__ == '__main__':
    main()
