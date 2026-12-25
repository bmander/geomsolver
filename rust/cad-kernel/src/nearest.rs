//! **The nearest point of an enclosed set, proved** (#699): whether any of a curve or a surface
//! comes nearer a point than the foot in hand, read off its enclosure (`enclose::Enclosed`) alone,
//! so of any kind that encloses its point and its first rates.
//!
//! The domain is halved, the piece that may come nearest first, and a piece is dropped where
//!
//! * its enclosed point stands no nearer than the foot, or the squared distance does by its mean
//!   value over the piece, `f(c) + ∇f · (x − c)`, which is off by the square of the piece's width;
//! * or the squared distance only rises or only falls across it: its nearest is on that side, which
//!   the piece beside it holds as well. On a side the rates may break across (`cuts`: the domain's
//!   ends and the breaks of the set), the side itself is read on.
//!
//! The middle of a piece nearer than the foot starts a nearer one. What is left is within `slack`
//! of the foot, so the halving ends by itself wherever the foot stands alone. Where a whole curve of
//! the set stands as near (a ball's centre), it would halve to the slack all along it: there it is
//! stopped (`PIECES`), and the foot is the nearest found and said not to be proved.
use crate::enclose::{c3,dot3,sub3,Enclosed};
use crate::util::interval::{Iv,Num};
use crate::geom::V;

/// The pieces one search reads before it stops unproved: an ordinary foot takes some two hundred.
const PIECES: usize = 20_000;

/// A piece's least width, as a part of its domain's: under it one is left unproved.
const LEAST: f64 = 1e-13;

/// The foot a search ends with: its parameters, how far it stands off, and whether nothing of the
/// set was shown to be nearer than it by more than the slack.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Foot<const P: usize> { pub at: [f64;P],pub d: f64,pub proved: bool }

/// A piece waiting: the least distance it may stand at, and its parameters.
struct Piece<const P: usize> { least: f64,over: [[f64;2];P] }

/// **The point of `of` nearest `p`, from the foot `from` and its distance**: over the box its `cuts`
/// span, each way's parameters in order, the domain's ends and every one between them its rates
/// break at. `settle` walks a nearer place on to its foot, and may be the identity; `reach` reads
/// how far a place stands from `p`. Nearest within `slack`.
pub fn nearest<const P: usize>(of: &dyn Enclosed<P>,cuts: &[Vec<f64>;P],p: V,from: ([f64;P],f64),slack: f64,
    reach: &dyn Fn([f64;P]) -> f64,settle: &dyn Fn([f64;P]) -> [f64;P]) -> Foot<P> {
    let (mut at,mut d) = from;
    let mut proved = true;
    let mut waiting: Vec<Piece<P>> = vec![Piece {least:0.,over:[[0.;2];P]}];
    for k in 0..P {
        waiting = waiting.iter().flat_map(|w| cuts[k].windows(2).map(|c| { let mut over = w.over; over[k] = [c[0],c[1]]; Piece {least:0.,over} })).collect();
    }
    let least: [f64;P] = std::array::from_fn(|k| match cuts[k][..] { [a,..,b] => LEAST*(b-a).abs(),_ => 0. });
    // (the last is the next read: they are kept with the nearest last)
    let mut read = 0;
    while let Some(Piece {least:bound,mut over}) = waiting.pop() {
        if d <= slack || bound >= d-slack { break }
        read += 1;
        if read > PIECES { proved = false; break }
        let held = of.enclose(over);
        proved &= held.proved;
        let off = sub3(held.at,c3(p));
        let rates: [Iv;P] = std::array::from_fn(|k| dot3(off,held.d[k]));
        let wide = |over: &[[f64;2];P],k: usize| over[k][1] > over[k][0];
        // where the distance runs one way, the side it falls to
        let (mut dropped,mut narrowed) = (false,false);
        for k in 0..P {
            if !wide(&over,k) { continue }
            let side = if rates[k].lo() > 0. { over[k][0] } else if rates[k].hi() < 0. { over[k][1] } else { continue };
            if cuts[k].contains(&side) { over[k] = [side;2]; narrowed = true } else { dropped = true }
        }
        if dropped { continue }
        let mid: [f64;P] = std::array::from_fn(|k| 0.5*(over[k][0]+over[k][1]));
        let here = reach(mid);
        if here < d-slack {
            let on = settle(mid);
            let there = reach(on);
            (at,d) = if there < here { (on,there) } else { (mid,here) };
        }
        let square = |x: [Iv;3]| x[0].square()+x[1].square()+x[2].square();
        let mean = (0..P).fold(square(sub3(of.place(mid.map(|m| [m,m])),c3(p))),|sum,k|
            sum+(rates[k]*(Iv::new(over[k][0],over[k][1])-Iv::point(mid[k]))).times(2.));
        let root = |x: Iv| Iv::point(x.lo().max(0.)).sqrt().lo().max(0.);
        let bound = bound.max(root(square(off))).max(root(mean));
        if bound >= d-slack { continue }
        if narrowed { push(&mut waiting,Piece {least:bound,over}); continue }
        // halved across the way it runs longest
        let long = |k: usize| (over[k][1]-over[k][0])*held.d[k].iter().map(|x| x.mag()).fold(0f64,|a,x| a.max(x));
        let Some(k) = (0..P).filter(|&k| over[k][1]-over[k][0] > least[k]).max_by(|&a,&b| long(a).total_cmp(&long(b))) else {
            proved = false;
            continue
        };
        for part in [[over[k][0],mid[k]],[mid[k],over[k][1]]] {
            let mut half = over;
            half[k] = part;
            push(&mut waiting,Piece {least:bound,over:half});
        }
    }
    Foot {at,d,proved}
}

/// `piece` in its place among the `waiting`, the nearest last.
fn push<const P: usize>(waiting: &mut Vec<Piece<P>>,piece: Piece<P>) {
    let i = waiting.partition_point(|w| w.least > piece.least);
    waiting.insert(i,piece);
}
