//! Pure graph algorithms used by diagnosis: Hopcroft–Karp bipartite matching, the coarse
//! Dulmage–Mendelsohn decomposition, connected components and the (2,3) pebble game.
//!
//! Inputs are plain integer adjacency lists so these stay independent of the sketch object model.
//! Iteration order is deterministic.

use std::collections::BTreeSet;

pub use cad_kernel::util::union_find::UnionFind;

/* -- Hopcroft–Karp ---------------------------------------------------------- */

/// Maximum bipartite matching.  `adj[u]` = right vertices adjacent to left u.  Returns mates with
/// -1 for unmatched.
pub fn hopcroft_karp(adj: &[Vec<usize>], n_right: usize) -> (Vec<i32>, Vec<i32>) {
    let n_left = adj.len();
    let mut mate_l = vec![-1i32; n_left];
    let mut mate_r = vec![-1i32; n_right];
    let mut dist = vec![0i32; n_left];

    loop {
        // BFS layering from the unmatched left vertices
        let mut q: Vec<usize> = Vec::new();
        let mut found = false;
        for u in 0..n_left {
            if mate_l[u] < 0 {
                dist[u] = 0;
                q.push(u);
            } else {
                dist[u] = -1;
            }
        }
        let mut head = 0;
        while head < q.len() {
            let u = q[head];
            head += 1;
            for &v in &adj[u] {
                let w = mate_r[v];
                if w < 0 {
                    found = true;
                } else if dist[w as usize] < 0 {
                    dist[w as usize] = dist[u] + 1;
                    q.push(w as usize);
                }
            }
        }
        if !found {
            break;
        }
        for u in 0..n_left {
            if mate_l[u] < 0 {
                dfs_augment(adj, u, &mut mate_l, &mut mate_r, &mut dist);
            }
        }
    }
    (mate_l, mate_r)
}

/// Iterative augmenting DFS along the BFS layers (recursion would blow the stack on the large
/// sketches the program targets).
fn dfs_augment(
    adj: &[Vec<usize>],
    root: usize,
    mate_l: &mut [i32],
    mate_r: &mut [i32],
    dist: &mut [i32],
) -> bool {
    // stack of (left vertex, next adjacency index to try) — the recursion, unrolled
    let mut stack: Vec<(usize, usize)> = vec![(root, 0)];
    while !stack.is_empty() {
        let (u, i) = *stack.last().unwrap();
        if i >= adj[u].len() {
            dist[u] = -1;
            stack.pop();
            if let Some(top) = stack.last_mut() {
                top.1 += 1;
            }
            continue;
        }
        let v = adj[u][i];
        let w = mate_r[v];
        if w < 0 {
            // free right vertex: every frame on the stack takes the edge it was trying
            for &(uu, ii) in stack.iter() {
                let vv = adj[uu][ii];
                mate_l[uu] = vv as i32;
                mate_r[vv] = uu as i32;
            }
            return true;
        }
        let w = w as usize;
        if dist[w] == dist[u] + 1 {
            stack.push((w, 0));
        } else {
            stack.last_mut().unwrap().1 += 1;
        }
    }
    false
}

/* -- Dulmage–Mendelsohn (coarse) -------------------------------------------- */

/// Coarse Dulmage–Mendelsohn decomposition of a bipartite graph rows x cols.
///
/// * `over`  — rows/cols reachable from an unmatched row by alternating paths: the
///   over-determined block (the difference is redundant equations);
/// * `under` — rows/cols reachable from an unmatched column: the under-determined block (the
///   difference is structurally free parameters);
/// * `well`  — everything else (square, perfectly matched).
#[derive(Clone, Debug)]
pub struct Dm {
    pub mate_row: Vec<i32>,
    pub mate_col: Vec<i32>,
    pub over_rows: Vec<usize>,
    pub over_cols: Vec<usize>,
    pub under_rows: Vec<usize>,
    pub under_cols: Vec<usize>,
    pub well_rows: Vec<usize>,
    pub well_cols: Vec<usize>,
    pub rank: usize,
    pub n_redundant: i64,
    pub n_free: i64,
}

pub fn dulmage_mendelsohn(adj: &[Vec<usize>], n_cols: usize) -> Dm {
    let n_rows = adj.len();
    let (mate_row, mate_col) = hopcroft_karp(adj, n_cols);
    let mut col_adj: Vec<Vec<usize>> = vec![Vec::new(); n_cols];
    for r in 0..n_rows {
        for &c in &adj[r] {
            col_adj[c].push(r);
        }
    }
    // over: alternating BFS from unmatched rows: row -(any)-> col -(matching)-> row
    let mut o_rows = vec![false; n_rows];
    let mut o_cols = vec![false; n_cols];
    let mut q: Vec<usize> = Vec::new();
    for r in 0..n_rows {
        if mate_row[r] < 0 {
            o_rows[r] = true;
            q.push(r);
        }
    }
    let mut h = 0;
    while h < q.len() {
        let r = q[h];
        h += 1;
        for &c in &adj[r] {
            if o_cols[c] {
                continue;
            }
            o_cols[c] = true;
            let r2 = mate_col[c];
            if r2 >= 0 && !o_rows[r2 as usize] {
                o_rows[r2 as usize] = true;
                q.push(r2 as usize);
            }
        }
    }
    // under: alternating BFS from unmatched cols: col -(any)-> row -(matching)-> col
    let mut u_rows = vec![false; n_rows];
    let mut u_cols = vec![false; n_cols];
    let mut q2: Vec<usize> = Vec::new();
    for c in 0..n_cols {
        if mate_col[c] < 0 {
            u_cols[c] = true;
            q2.push(c);
        }
    }
    let mut h = 0;
    while h < q2.len() {
        let c = q2[h];
        h += 1;
        for &r in &col_adj[c] {
            if u_rows[r] {
                continue;
            }
            u_rows[r] = true;
            let c2 = mate_row[r];
            if c2 >= 0 && !u_cols[c2 as usize] {
                u_cols[c2 as usize] = true;
                q2.push(c2 as usize);
            }
        }
    }
    let mut dm = Dm {
        mate_row,
        mate_col,
        over_rows: Vec::new(),
        over_cols: Vec::new(),
        under_rows: Vec::new(),
        under_cols: Vec::new(),
        well_rows: Vec::new(),
        well_cols: Vec::new(),
        rank: 0,
        n_redundant: 0,
        n_free: 0,
    };
    for r in 0..n_rows {
        if o_rows[r] {
            dm.over_rows.push(r)
        } else if u_rows[r] {
            dm.under_rows.push(r)
        } else {
            dm.well_rows.push(r)
        }
    }
    for c in 0..n_cols {
        if o_cols[c] {
            dm.over_cols.push(c)
        } else if u_cols[c] {
            dm.under_cols.push(c)
        } else {
            dm.well_cols.push(c)
        }
    }
    dm.rank = dm.mate_row.iter().filter(|&&m| m >= 0).count();
    dm.n_redundant = dm.over_rows.len() as i64 - dm.over_cols.len() as i64;
    dm.n_free = dm.under_cols.len() as i64 - dm.under_rows.len() as i64;
    dm
}

/* -- block-triangular order of the well-determined part ---------------------- */

/// The well-determined part of a DM decomposition, sorted into its strongly connected blocks.
///
/// Row `r` *reads* the row matched to each column it touches; a block is a set of rows that read
/// one another round a cycle, and so must be solved together, while a row that only reads rows
/// of earlier blocks is solved once they are.  `rows[k]` is block `k`'s rows (of `adj`,
/// ascending), in a solve order: every block a block reads stands before it, and among blocks
/// ready together the one holding the lowest row goes first, so the order is the document's
/// wherever the structure leaves it free.  `level[k]` is how deep block `k` sits — 1 for a block
/// that reads no other — so the longest chain is the largest level.
///
/// A row of the over- or under-determined part is in no block: it has no square partner to be
/// solved against, and what it reads of the well part is read, not solved for.  (`Blt`: the
/// block lower-triangular form, as `Dm` is the decomposition.)
#[derive(Clone, Debug, Default)]
pub struct Blt {
    pub rows: Vec<Vec<usize>>,
    pub level: Vec<usize>,
}

pub fn blocks(adj: &[Vec<usize>], dm: &Dm) -> Blt {
    blocks_of(adj, &dm.well_rows, &dm.mate_col)
}

/// **The under-determined part of a DM decomposition in a block-triangular order of its own**
/// (#858): its columns no row is matched to, which nothing in the part determines — free, each
/// one, and so first — and its rows in the strongly connected blocks of the square system they
/// make with the columns matched to them, in a solve order (`blocks`).  A row of a block reads its
/// own block's columns, the free ones and those of blocks before it, never a later block's: so
/// the part is block lower-triangular, its diagonal blocks square, as the well part is.  The
/// matching holds the part's rows to its columns (an under row's mate is an under column), so
/// the blocks are of the part alone.  Read whole, a chain of parts each turning on the one before
/// is one under-determined lump, its factor the cube of all of them; read so, it is a block per
/// link.
pub fn under_blocks(adj: &[Vec<usize>], dm: &Dm) -> (Vec<usize>, Blt) {
    let free = dm.under_cols.iter().copied().filter(|&c| dm.mate_col[c] < 0).collect();
    (free, blocks_of(adj, &dm.under_rows, &dm.mate_col))
}

/// **The over-determined part in a block-triangular order of its own**: each of the part's columns
/// is matched to one of its rows, and those rows make a square system with the columns, in
/// strongly connected blocks in a solve order (`blocks`), as the well part's do; each other row of
/// the part (a redundant one, which reads only the part's columns) joins the block whose columns
/// are the last it reads.  So the part is block lower-triangular, each diagonal block as many rows
/// as columns or more: where each is of full column rank, the part is (a null vector's share of
/// each block is nought in turn), and its rank is read a block at a time (`follow::Jacobian`), not
/// of the whole part at once.  Each block's rows, ascending.
pub fn over_blocks(adj: &[Vec<usize>], dm: &Dm) -> Blt {
    let matched: Vec<usize> = dm.over_rows.iter().copied().filter(|&r| dm.mate_row[r] >= 0).collect();
    let mut blt = blocks_of(adj, &matched, &dm.mate_col);
    let mut block_of = vec![usize::MAX; dm.mate_col.len()];
    for (k, rows) in blt.rows.iter().enumerate() {
        for &r in rows {
            block_of[dm.mate_row[r] as usize] = k;
        }
    }
    for &r in dm.over_rows.iter().filter(|&&r| dm.mate_row[r] < 0) {
        if let Some(k) = adj[r].iter().map(|&c| block_of[c]).filter(|&k| k != usize::MAX).max() {
            blt.rows[k].push(r);
        }
    }
    for rows in &mut blt.rows {
        rows.sort_unstable();
    }
    blt
}

/// `rows`, each matched to a column (`mate_col`), sorted into the strongly connected blocks of
/// the square system they make with the columns matched to them, in a solve order (`blocks`).  A
/// column matched to no row of `rows` is read, never solved for.
fn blocks_of(adj: &[Vec<usize>], rows: &[usize], mate_col: &[i32]) -> Blt {
    let n = rows.len();
    let mut pos = vec![usize::MAX; adj.len()];
    for (i, &r) in rows.iter().enumerate() {
        pos[r] = i;
    }
    // v reads w: the row matched to a column v touches, when that row is one of `rows`
    let succ: Vec<Vec<usize>> = rows
        .iter()
        .enumerate()
        .map(|(v, &r)| {
            let mut s: Vec<usize> = adj[r]
                .iter()
                .filter_map(|&c| {
                    let m = mate_col[c];
                    (m >= 0 && pos[m as usize] != usize::MAX).then(|| pos[m as usize])
                })
                .filter(|&w| w != v)
                .collect();
            s.sort_unstable();
            s.dedup();
            s
        })
        .collect();
    let comps = tarjan(&succ);
    let mut comp_of = vec![0usize; n];
    for (k, c) in comps.iter().enumerate() {
        for &v in c {
            comp_of[v] = k;
        }
    }
    // the condensed graph, read as "k needs j": Kahn's walk, the lowest row first among ready
    let mut needs: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); comps.len()];
    let mut feeds: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); comps.len()];
    for v in 0..n {
        for &w in &succ[v] {
            let (k, j) = (comp_of[v], comp_of[w]);
            if k != j {
                needs[k].insert(j);
                feeds[j].insert(k);
            }
        }
    }
    let first: Vec<usize> =
        comps.iter().map(|c| c.iter().map(|&v| rows[v]).min().unwrap()).collect();
    let mut waiting: Vec<usize> = needs.iter().map(|s| s.len()).collect();
    let mut ready: BTreeSet<(usize, usize)> =
        (0..comps.len()).filter(|&k| waiting[k] == 0).map(|k| (first[k], k)).collect();
    let mut level = vec![0usize; comps.len()];
    let mut out = Blt::default();
    while let Some((_, k)) = ready.pop_first() {
        level[k] = 1 + needs[k].iter().map(|&j| level[j]).max().unwrap_or(0);
        let mut block: Vec<usize> = comps[k].iter().map(|&v| rows[v]).collect();
        block.sort_unstable();
        out.rows.push(block);
        out.level.push(level[k]);
        for &f in &feeds[k] {
            waiting[f] -= 1;
            if waiting[f] == 0 {
                ready.insert((first[f], f));
            }
        }
    }
    out
}

/// How many rows the largest block `blocks` would make holds, for a square `adj` perfectly
/// matched by `mate_col`: the strongly connected components alone, not their order — what a
/// choice among many matchings compares (`System::tearing`).
pub fn widest_block(adj: &[Vec<usize>], mate_col: &[i32]) -> usize {
    let succ: Vec<Vec<usize>> = adj.iter().enumerate()
        .map(|(v, cols)| cols.iter().map(|&c| mate_col[c] as usize).filter(|&w| w != v).collect())
        .collect();
    tarjan(&succ).iter().map(Vec::len).max().unwrap_or(0)
}

/// Strongly connected components of `succ` (Tarjan), iteratively, since a layout's chains are
/// long enough to matter to a recursive walk's stack.  A component comes out after every one it
/// reaches: read `succ` as what each depends on, and that is an order to solve them in.
pub(crate) fn tarjan(succ: &[Vec<usize>]) -> Vec<Vec<usize>> {
    let n = succ.len();
    let (mut index, mut low, mut on) = (vec![usize::MAX; n], vec![0; n], vec![false; n]);
    let (mut stack, mut out, mut next) = (Vec::new(), Vec::new(), 0);
    for root in 0..n {
        if index[root] != usize::MAX {
            continue;
        }
        let mut work = vec![(root, 0usize)];
        while let Some(&mut (v, ref mut k)) = work.last_mut() {
            if *k == 0 {
                index[v] = next;
                low[v] = next;
                next += 1;
                stack.push(v);
                on[v] = true;
            }
            if *k < succ[v].len() {
                let w = succ[v][*k];
                *k += 1;
                if index[w] == usize::MAX {
                    work.push((w, 0));
                } else if on[w] {
                    low[v] = low[v].min(index[w]);
                }
                continue;
            }
            work.pop();
            if let Some(&(u, _)) = work.last() {
                low[u] = low[u].min(low[v]);
            }
            if low[v] == index[v] {
                let mut comp = Vec::new();
                loop {
                    let w = stack.pop().unwrap();
                    on[w] = false;
                    comp.push(w);
                    if w == v {
                        break;
                    }
                }
                out.push(comp);
            }
        }
    }
    out
}

/* -- connected components of a bipartite graph ------------------------------- */

pub struct BipComponents {
    pub comp_row: Vec<usize>,
    pub comp_col: Vec<usize>,
    pub count: usize,
}

impl BipComponents {
    /// The rows and the columns of each, `rows` and `cols` what they are called.
    pub fn split(&self, rows: &[usize], cols: &[usize]) -> Vec<(Vec<usize>, Vec<usize>)> {
        let mut out = vec![(Vec::new(), Vec::new()); self.count];
        for (&r, &k) in rows.iter().zip(&self.comp_row) {
            out[k].0.push(r);
        }
        for (&c, &k) in cols.iter().zip(&self.comp_col) {
            out[k].1.push(c);
        }
        out
    }
}

pub fn bipartite_components(adj: &[Vec<usize>], n_cols: usize) -> BipComponents {
    let n_rows = adj.len();
    let mut uf = UnionFind::new(n_rows + n_cols);
    for r in 0..n_rows {
        for &c in &adj[r] {
            uf.union(r, n_rows + c);
        }
    }
    let (label, count) = uf.labels();
    BipComponents {
        comp_row: label[..n_rows].to_vec(),
        comp_col: label[n_rows..].to_vec(),
        count,
    }
}

/* -- (2,3) pebble game ------------------------------------------------------ */

#[derive(Clone, Debug)]
pub struct PebbleResult {
    /// Edge indices accepted, in insertion order.
    pub independent: Vec<usize>,
    /// Edge indices rejected: dependent on earlier ones.
    pub redundant: Vec<usize>,
    /// Maximal rigid clusters (size >= 2), each sorted.
    pub components: Vec<Vec<usize>>,
    /// 2n - 3 - |independent| for n >= 2.
    pub dof: usize,
}

impl PebbleResult {
    pub fn is_rigid(&self) -> bool {
        self.dof == 0
    }
}

/// (k=2, l=3) pebble game (Jacobs & Hendrickson; components per Lee & Streinu).  Decides generic
/// rigidity of bar frameworks in the plane: an edge is independent iff 4 pebbles can be gathered
/// on its endpoints; a rigid component is found when, after inserting an edge, no free pebble
/// outside its endpoints is reachable.
pub fn pebble_game(n: usize, edges: &[(usize, usize)]) -> PebbleResult {
    let mut peb = vec![2i32; n];
    let mut out: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    let mut rev: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    let mut independent = Vec::new();
    let mut redundant = Vec::new();
    // components by identity: a vertex records which component *slots* contain it, so subsuming
    // one only touches its own members rather than all n vertices
    let mut components: Vec<Vec<usize>> = Vec::new();
    let mut comps_of: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    let mut alive: Vec<bool> = Vec::new();
    let mut free_pebbles: BTreeSet<usize> = (0..n).collect();

    for (ei, &(u, v)) in edges.iter().enumerate() {
        if u == v || comps_of[u].intersection(&comps_of[v]).next().is_some() {
            redundant.push(ei);
            continue;
        }
        while peb[u] + peb[v] < 4 {
            if !find_pebble(u, v, &mut peb, &mut out, &mut rev, &mut free_pebbles)
                && !find_pebble(v, u, &mut peb, &mut out, &mut rev, &mut free_pebbles)
            {
                break;
            }
        }
        if peb[u] + peb[v] < 4 {
            redundant.push(ei);
            continue;
        }
        peb[u] -= 1;
        if peb[u] == 0 {
            free_pebbles.remove(&u);
        }
        out[u].insert(v);
        rev[v].insert(u);
        independent.push(ei);

        // component detection: u, v now hold exactly 3 pebbles.  If some other free pebble is
        // reachable, no new component; else the component is every vertex that cannot reach a
        // free pebble outside {u, v}.
        let reach = reachable(&out, &[u, v]);
        if reach.iter().any(|&w| w != u && w != v && peb[w] > 0) {
            continue;
        }
        let free: Vec<usize> =
            free_pebbles.iter().copied().filter(|&w| w != u && w != v).collect();
        let can_reach_free = reachable(&rev, &free);
        let comp: Vec<usize> = (0..n).filter(|w| !can_reach_free.contains(w)).collect();
        let cset: BTreeSet<usize> = comp.iter().copied().collect();
        let slot = components.len();
        // subsume the components contained in the new one, touching only their own vertices
        for (si, c) in components.iter().enumerate() {
            if alive[si] && c.iter().all(|w| cset.contains(w)) {
                alive[si] = false;
                for &w in c {
                    comps_of[w].remove(&si);
                }
            }
        }
        for &w in &comp {
            comps_of[w].insert(slot);
        }
        components.push(comp);
        alive.push(true);
    }
    let mut kept: Vec<Vec<usize>> = components
        .into_iter()
        .zip(alive)
        .filter(|(_, a)| *a)
        .map(|(c, _)| c)
        .collect();
    kept.sort_by(|a, b| {
        (a.first().copied().unwrap_or(0), a.len()).cmp(&(b.first().copied().unwrap_or(0), b.len()))
    });
    let dof = if n >= 2 { (2 * n).saturating_sub(3 + independent.len()) } else { 0 };
    PebbleResult { independent, redundant, components: kept, dof }
}

/// DFS from `src` for a vertex (other than `src`, `exclude`) holding a pebble; on success move it
/// to `src` by reversing the path.
fn find_pebble(
    src: usize,
    exclude: usize,
    peb: &mut [i32],
    out: &mut [BTreeSet<usize>],
    rev: &mut [BTreeSet<usize>],
    free_pebbles: &mut BTreeSet<usize>,
) -> bool {
    let mut stack = vec![src];
    let mut seen: BTreeSet<usize> = BTreeSet::new();
    seen.insert(src);
    seen.insert(exclude);
    let mut parent: Vec<i32> = vec![-1; peb.len()];
    while let Some(u) = stack.pop() {
        let succ: Vec<usize> = out[u].iter().copied().collect();
        for w in succ {
            if seen.contains(&w) {
                continue;
            }
            seen.insert(w);
            parent[w] = u as i32;
            if peb[w] > 0 {
                peb[w] -= 1;
                if peb[w] == 0 {
                    free_pebbles.remove(&w);
                }
                peb[src] += 1;
                free_pebbles.insert(src);
                let mut x = w;
                while x != src {
                    let p = parent[x] as usize;
                    out[p].remove(&x);
                    rev[x].remove(&p);
                    out[x].insert(p);
                    rev[p].insert(x);
                    x = p;
                }
                return true;
            }
            stack.push(w);
        }
    }
    false
}

fn reachable(adj: &[BTreeSet<usize>], srcs: &[usize]) -> BTreeSet<usize> {
    let mut seen: BTreeSet<usize> = srcs.iter().copied().collect();
    let mut stack: Vec<usize> = srcs.to_vec();
    while let Some(u) = stack.pop() {
        for &w in &adj[u] {
            if seen.insert(w) {
                stack.push(w);
            }
        }
    }
    seen
}
