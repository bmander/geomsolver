//! Portable records shared with the compiler. Little-endian, fixed width even on wasm32,
//! with explicit field lists. Adding a field or variant must break the build until the
//! schema says how it travels. A record never contains pointers or a process's caches.
//! These are build products for a matching compiler, not a document interchange format.
use std::collections::{BTreeMap, BTreeSet};

pub trait Wire: Sized {
    fn put(&self, out: &mut Vec<u8>) -> Option<()>;
    fn get(input: &mut Reader<'_>) -> Option<Self>;
}

pub struct Reader<'a> {
    bytes: &'a [u8],
    depth: usize,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Self { Self { bytes, depth: 0 } }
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
        }
    )* };
}
numbers!(u8, i8, u16, i16, u32, i32, u64, i64, f64);

impl Wire for usize {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { (*self as u64).put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> { r.read::<u64>()?.try_into().ok() }
}

impl Wire for bool {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { (*self as u8).put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        match r.read::<u8>()? { 0 => Some(false), 1 => Some(true), _ => None }
    }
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
}

macro_rules! pointer {
    ($p:ident) => {
        impl<T: Wire> Wire for $p<T> {
            fn put(&self, out: &mut Vec<u8>) -> Option<()> { (**self).put(out) }
            fn get(r: &mut Reader<'_>) -> Option<Self> { Some($p::new(r.read()?)) }
        }
    };
}
use std::{rc::Rc, sync::Arc};
pointer!(Box);
pointer!(Rc);
pointer!(Arc);

impl<T: Wire, const N: usize> Wire for [T; N] {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        for v in self { v.put(out)?; }
        Some(())
    }
    fn get(r: &mut Reader<'_>) -> Option<Self> {
        (0..N).map(|_| r.read::<T>()).collect::<Option<Vec<_>>>()?.try_into().ok()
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
        }
    };
}
tuple!(A 0, B 1);
tuple!(A 0, B 1, C 2);
tuple!(A 0, B 1, C 2, D 3);
tuple!(A 0, B 1, C 2, D 3, E 4);

macro_rules! sequence {
    ($t:ty, $($name:ident $(:$bound:ident)?),+) => {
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
        }
    };
    (@put $v:ident $out:ident K V) => { $v.0.put($out)?; $v.1.put($out)?; };
    (@put $v:ident $out:ident T) => { $v.put($out)?; };
}
sequence!(Vec<T>, T);
sequence!(BTreeSet<T>, T:Ord);
sequence!(BTreeMap<K,V>, K:Ord, V);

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
}

impl Wire for Arc<[String]> {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { self.to_vec().put(out) }
    fn get(r: &mut Reader<'_>) -> Option<Self> { Some(r.read::<Vec<String>>()?.into()) }
}
