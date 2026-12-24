//! Portable records shared with the compiler. Little-endian, fixed width even on wasm32,
//! with explicit field lists. Adding a field or variant must break the build until the
//! schema says how it travels. A record never contains pointers or a process's caches.
//! These are build products for a matching compiler, not a document interchange format.
use std::any::Any;
use std::collections::{BTreeMap, BTreeSet};

pub trait Wire: Sized {
    fn put(&self, out: &mut Vec<u8>) -> Option<()>;
    fn get(input: &mut Reader<'_>) -> Option<Self>;

    /// Everything a record holds handed to `f`, itself first and then its fields, each as what it
    /// is: a rewriting that must miss no field walks by the schema that must miss none.  No type
    /// has it by default, so one written by hand says what it holds: `whole` where it is nothing
    /// a visitor changes a part of.
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static;
}

/// `Wire::each` of a type handed over whole.
#[macro_export]
macro_rules! whole {
    () => {
        fn each(&mut self, f: &mut dyn FnMut(&mut dyn std::any::Any)) where Self: 'static {
            f(self)
        }
    };
}

pub struct Reader<'a> {
    bytes: &'a [u8],
    depth: usize,
    /// Relocate a standalone definition when linking it into a larger program.
    pub source_base: u32,
    pub first_stmt: u32,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Self { Self { bytes, depth: 0, source_base: 0, first_stmt: 0 } }
    pub fn done(&self) -> bool { self.bytes.is_empty() }
    pub fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let (a, b) = self.bytes.split_at_checked(n)?;
        self.bytes = b;
        Some(a)
    }
    pub fn read<T: Wire>(&mut self) -> Option<T> {
        if self.depth >= 256 { return None }
        self.depth += 1;
        let item = T::get(self);
        self.depth -= 1;
        item
    }
}

macro_rules! numbers {
    ($($t:ty),*) => { $(
        impl Wire for $t {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                out.extend(self.to_le_bytes());
                Some(())
            }
            fn get(r: &mut Reader<'_>) -> Option<Self> {
                Some(Self::from_le_bytes(r.take(size_of::<Self>())?.try_into().ok()?))
            }
            crate::whole!();
        }
    )* };
}
numbers!(u8, i8, u16, i16, u32, i32, u64, i64, f64);

impl Wire for usize {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { (*self as u64).put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> { r.read::<u64>()?.try_into().ok() }
    crate::whole!();
}

impl Wire for bool {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { (*self as u8).put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        match r.read::<u8>()? { 0 => Some(false), 1 => Some(true), _ => None }
    }
    crate::whole!();
}

impl Wire for String {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        u32::try_from(self.len()).ok()?.put(out)?;
        out.extend_from_slice(self.as_bytes());
        Some(())
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        let n = r.read::<u32>()?;
        Some(std::str::from_utf8(r.take(n as usize)?).ok()?.to_owned())
    }
    crate::whole!();
}

impl<T: Wire> Wire for Option<T> {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.is_some().put(out)?;
        if let Some(v) = self { v.put(out)?; }
        Some(())
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        Some(if r.read()? { Some(r.read()?) } else { None })
    }
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static {
        f(self);
        if let Some(v) = self { v.each(f); }
    }
}

macro_rules! pointer {
    ($p:ident, $($each:tt)+) => {
        impl<T: Wire> Wire for $p<T> {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> { (**self).put(out) }
            fn get(r: &mut Reader<'_>) -> Option<Self> { Some($p::new(r.read()?)) }
            $($each)+
        }
    };
}
use std::{rc::Rc, sync::Arc};
pointer!(Box, fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static {
    (**self).each(f);
});
// shared, so nothing in one is changed
pointer!(Rc, crate::whole!(););
pointer!(Arc, crate::whole!(););

impl<T: Wire, const N: usize> Wire for [T; N] {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        for v in self { v.put(out)?; }
        Some(())
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        (0..N).map(|_| r.read::<T>()).collect::<Option<Vec<_>>>()?.try_into().ok()
    }
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static {
        for v in self { v.each(f); }
    }
}

macro_rules! tuple {
    ($($name:ident $i:tt),+) => {
        impl<$($name: Wire),+> Wire for ($($name,)+) {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                $(self.$i.put(out)?;)+
                Some(())
            }
            fn get(r: &mut Reader<'_>) -> Option<Self> { Some(($(r.read::<$name>()?,)+)) }
            fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static {
                $(self.$i.each(f);)+
            }
        }
    };
}
tuple!(A 0, B 1);
tuple!(A 0, B 1, C 2);
tuple!(A 0, B 1, C 2, D 3);
tuple!(A 0, B 1, C 2, D 3, E 4);

macro_rules! sequence {
    ($t:ty, $($name:ident $(:$bound:ident)?),+; $($each:tt)+) => {
        impl<$($name: Wire $(+ $bound)?),+> Wire for $t {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                u32::try_from(self.len()).ok()?.put(out)?;
                for item in self { sequence!(@put item out $($name)+); }
                Some(())
            }
            fn get(r: &mut Reader<'_>) -> Option<Self> {
                let n = r.read::<u32>()?;
                if n as usize > r.bytes.len() { return None }
                (0..n).map(|_| r.read()).collect()
            }
            $($each)+
        }
    };
    (@put $v:ident $out:ident K V) => { $v.0.put($out)?; $v.1.put($out)?; };
    (@put $v:ident $out:ident T) => { $v.put($out)?; };
}
sequence!(Vec<T>, T; fn each(&mut self, f: &mut dyn FnMut(&mut dyn Any)) where Self: 'static {
    f(self);
    for item in self { item.each(f); }
});
sequence!(BTreeSet<T>, T:Ord; crate::whole!(););
sequence!(BTreeMap<K,V>, K:Ord, V; crate::whole!(););

#[macro_export]
macro_rules! record {
    ($t:ty { $($f:tt),* $(; $($skip:ident),*)? }) => {
        impl $crate::archive::Wire for $t {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                $(self.$f.put(out)?;)*
                Some(())
            }
            fn get(r: &mut $crate::archive::Reader<'_>) -> Option<Self> {
                Some(Self { $($f: r.read()?,)* $($($skip: Default::default(),)*)? })
            }
            fn each(&mut self, f: &mut dyn FnMut(&mut dyn std::any::Any)) where Self: 'static {
                f(self);
                $($crate::archive::Wire::each(&mut self.$f, f);)*
            }
        }
    };
}

#[macro_export]
macro_rules! choice {
    ($t:ty { $($v:ident $(($($a:ident),*))? $({$($f:ident),*})?),* }) => {
        impl $crate::archive::Wire for $t {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> {
                enum Tag { $($v),* }
                match self {
                    $(Self::$v $(($($a),*))? $({$($f),*})? => {
                        (Tag::$v as u16).put(out)?;
                        $($($a.put(out)?;)*)?
                        $($($f.put(out)?;)*)?
                    })*
                }
                Some(())
            }
            fn get(r: &mut $crate::archive::Reader<'_>) -> Option<Self> {
                enum Tag { $($v),* }
                let tag = r.read::<u16>()?;
                $(if tag == Tag::$v as u16 {
                    return Some(Self::$v $(($($crate::choice!(@field r $a)),*))? $({$($f: r.read()?),*})?);
                })*
                None
            }
            fn each(&mut self, visit: &mut dyn FnMut(&mut dyn std::any::Any)) where Self: 'static {
                visit(self);
                match self {
                    $(Self::$v $(($($a),*))? $({$($f),*})? => {
                        $($($crate::archive::Wire::each($a, visit);)*)?
                        $($($crate::archive::Wire::each($f, visit);)*)?
                    })*
                }
            }
        }
    };
    (@field $r:ident $a:ident) => { $r.read()? };
}

impl Wire for crate::units::Units {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.stated().map(String::from).put(out)
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        match r.read::<Option<String>>()? {
            Some(name) => Self::with_length(&name).ok(),
            None => Some(Self::default()),
        }
    }
    crate::whole!();
}

impl Wire for crate::model::Given {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.digest().put(out)?;
        crate::brep::swept::dump::write(self.brep()).ok()?.put(out)
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        let id = r.read()?;
        Some(Self::new(crate::brep::swept::dump::read(&r.read::<String>()?).ok()?, id))
    }
    crate::whole!();
}

crate::record!(crate::brep::recipe::FamilyWall { name, run, closed, nodes });

/// A face family's walls, but for a carry its statements say, read of the drawing each time.
impl Wire for crate::brep::recipe::Family {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        if self.carry.is_some() { return None }
        self.spans.put(out)?;
        self.at.put(out)?;
        self.vanish.put(out)?;
        self.loops.put(out)
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        Some(Self { spans: r.read()?, at: r.read()?, vanish: r.read()?, loops: r.read()?, carry: None })
    }
    crate::whole!();
}

/// An edge's kind: a tool's curve or contact, posed, has no form here.
impl Wire for crate::brep::family::Run {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        match self {
            Self::Line => 0u8.put(out),
            Self::Round => 1u8.put(out),
            Self::Spline { degree, knots, weights } => {
                2u8.put(out)?;
                degree.put(out)?;
                knots.put(out)?;
                weights.put(out)
            }
            Self::Carried(_) | Self::Contact(_) => None,
        }
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        match r.read::<u8>()? {
            0 => Some(Self::Line),
            1 => Some(Self::Round),
            2 => Some(Self::Spline { degree: r.read()?, knots: r.read()?, weights: r.read()? }),
            _ => None,
        }
    }
    crate::whole!();
}

impl Wire for Arc<[String]> {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { self.to_vec().put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> { Some(r.read::<Vec<String>>()?.into()) }
    crate::whole!();
}

/// Content identity shared by model and geometry records, independent of the host.
pub fn digest_bytes(b: &[u8]) -> u64 {
    const K: u64 = 0x9e37_79b9_7f4a_7c15;
    const M: u64 = 0xff51_afd7_ed55_8ccd;
    let mut h: u64 = 0x243f_6a88_85a3_08d3 ^ (b.len() as u64).wrapping_mul(K);
    let mut words = b.chunks_exact(8);
    for w in &mut words {
        let mut x = [0u8; 8];
        x.copy_from_slice(w);
        h = (h ^ u64::from_le_bytes(x)).wrapping_mul(K);
        h ^= h >> 29;
    }
    let mut x = [0u8; 8];
    x[..words.remainder().len()].copy_from_slice(words.remainder());
    h = (h ^ u64::from_le_bytes(x)).wrapping_mul(K);
    h ^= h >> 32;
    h = h.wrapping_mul(M);
    h ^ (h >> 33)
}
