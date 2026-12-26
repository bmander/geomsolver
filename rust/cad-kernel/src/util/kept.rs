//! **What is read once of a thing, kept in it** (#1082): a slot a curve, a sheet or a patch holds
//! for what is derived from it alone — a spline's span index, a net's tree of poles, a size — read
//! the first time it is asked, by whichever thread asks first (the others asking at once wait for
//! it), and kept for as long as the thing lasts.  Nothing is kept beside the thing, by its address
//! or otherwise: two things share nothing, and what one was asked reaches no other.
//!
//! The slot is no part of what the thing is: a clone starts empty (a clone is made to be changed,
//! and what was read of the original is not read of the change), every slot equals every other,
//! and none prints.  A thing changed in place after it was read is a thing read wrongly: the
//! kernel changes a curve or a sheet only as it builds it, before anything reads it, and makes a
//! changed one through its constructors, which start empty.
use std::sync::OnceLock;

/// **A value read once of the thing that holds the slot** (the module's account).
pub struct Kept<T>(OnceLock<T>);

impl<T> Kept<T> {
    /// An empty slot.
    pub const fn new() -> Kept<T> { Kept(OnceLock::new()) }
    /// What is kept, `read` of it the first time.
    pub fn get(&self,read: impl FnOnce() -> T) -> &T { self.0.get_or_init(read) }
    /// What is kept, where it has been read.
    pub fn held(&self) -> Option<&T> { self.0.get() }
}

/// **How much more a thing may keep**: what it keeps past that is read again each time, the same.
#[derive(Debug)]
pub struct Room(std::sync::atomic::AtomicUsize);

impl Room {
    /// Room for `n`.
    pub const fn new(n: usize) -> Room { Room(std::sync::atomic::AtomicUsize::new(n)) }
    /// `n` of it taken, where there are so many.
    pub fn take(&self,n: usize) -> bool {
        use std::sync::atomic::Ordering::Relaxed;
        self.0.try_update(Relaxed,Relaxed,|x| x.checked_sub(n)).is_ok()
    }
}

impl<T> Default for Kept<T> {
    fn default() -> Kept<T> { Kept::new() }
}

impl<T> Clone for Kept<T> {
    fn clone(&self) -> Kept<T> { Kept::new() }
}

impl<T> PartialEq for Kept<T> {
    fn eq(&self,_: &Kept<T>) -> bool { true }
}

impl<T> std::fmt::Debug for Kept<T> {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { f.write_str("Kept") }
}

/// **The last few answers to one question, by what was asked** (`Held::get`): a curve's foot of
/// a point asked twice running — a trace asks a swept surface its distance and then its gradient
/// at one point, both through the foot — answered once.  The answer is a function of what was
/// asked, so held or read again, the same: a thread that finds the answers in another's hands
/// reads its own and holds nothing, rather than wait.  A clone starts empty, as `Kept`.
pub struct Held<K,V,const N: usize>(std::sync::Mutex<([Option<(K,V)>;N],usize)>);

impl<K: PartialEq + Copy,V: Copy,const N: usize> Held<K,V,N> {
    /// None held.
    pub fn new() -> Held<K,V,N> { Held(std::sync::Mutex::new(([None;N],0))) }
    /// The answer held for `k`, `read` of it where none is, held in place of the oldest.
    pub fn get(&self,k: K,read: impl FnOnce() -> V) -> V {
        let held = self.held().and_then(|h| h.0.iter().flatten().find(|e| e.0 == k).map(|e| e.1));
        if let Some(v) = held { return v }
        let v = read();
        if let Some(mut h) = self.held() {
            let (slots,next) = &mut *h;
            slots[*next] = Some((k,v));
            *next = (*next+1)%N;
        }
        v
    }
    /// The answers, where no other thread has them in hand.
    fn held(&self) -> Option<std::sync::MutexGuard<'_,([Option<(K,V)>;N],usize)>> {
        match self.0.try_lock() {
            Ok(h) => Some(h),
            Err(std::sync::TryLockError::Poisoned(e)) => Some(e.into_inner()),
            Err(std::sync::TryLockError::WouldBlock) => None,
        }
    }
}

impl<K: PartialEq + Copy,V: Copy,const N: usize> Default for Held<K,V,N> {
    fn default() -> Held<K,V,N> { Held::new() }
}

impl<K: PartialEq + Copy,V: Copy,const N: usize> Clone for Held<K,V,N> {
    fn clone(&self) -> Held<K,V,N> { Held::new() }
}

impl<K,V,const N: usize> PartialEq for Held<K,V,N> {
    fn eq(&self,_: &Held<K,V,N>) -> bool { true }
}

impl<K,V,const N: usize> std::fmt::Debug for Held<K,V,N> {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { f.write_str("Held") }
}
