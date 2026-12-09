//! `par`: work spread over the cores and answered in order, whatever the threads did.
use cad_kernel::util::par;

#[test]
fn a_map_is_the_serial_map_in_order() {
    let items: Vec<u64> = (0..1000).collect();
    let squares = par::map(&items,|&x| x*x);
    assert_eq!(squares,items.iter().map(|&x| x*x).collect::<Vec<_>>());
    assert!(par::indices(0,|i| i).is_empty());
}

#[test]
fn each_thread_keeps_its_own_state() {
    // a state counting the items its thread took: the counts over every thread cover the items once
    let taken = par::indices_with(500,|| 0_usize,|seen,i| { *seen += 1; (i,*seen) });
    assert_eq!(taken.iter().map(|(i,_)| *i).collect::<Vec<_>>(),(0..500).collect::<Vec<_>>());
    assert!(taken.iter().all(|&(_,seen)| seen >= 1));
    assert!(par::threads() >= 1);
}

#[test]
fn a_sort_on_every_core_is_the_serial_sort() {
    // a scrambled run of packed keys, long enough to be split, and lengths about the run's size
    let mut rng = cad_kernel::util::rng::Rng::new(7);
    for n in [0,1,5,(1 << 16)-1,1 << 16,(1 << 16)+3,200_001,1 << 20] {
        let keys: Vec<u128> = (0..n).map(|i| ((rng.uniform(0.,1e6) as u128) << 32) | i as u128 % 977).collect();
        let (mut mine,mut serial) = (keys.clone(),keys);
        par::sort(&mut mine);
        serial.sort_unstable();
        assert_eq!(mine,serial,"{n} keys");
    }
}

/// **A map inside a map is the serial map** (`par::indices_with`'s pool): an item's own map runs on
/// its thread alone, and every answer is where the serial map puts it.
#[test]
fn a_map_inside_a_map_is_the_serial_map() {
    let outer: Vec<Vec<u64>> = par::indices(64,|i| par::indices(100,|j| (i*100+j) as u64));
    for (i,row) in outer.iter().enumerate() {
        assert_eq!(*row,(0..100).map(|j| (i*100+j) as u64).collect::<Vec<_>>());
    }
}

/// **Maps one after another, many, each answer in order** (the pool's threads kept and given each
/// map in turn): no map is answered with another's items, none waits on a thread that is gone.
#[test]
fn many_maps_one_after_another_each_answer_in_order() {
    for n in 0..300usize {
        let items: Vec<usize> = (0..n%37).collect();
        assert_eq!(par::map(&items,|&x| x*n),items.iter().map(|&x| x*n).collect::<Vec<_>>(),"{n}");
    }
}

/// **A panic in an item reaches the caller, and the pool works on after it**: the map's panic is
/// the item's, carried out of the map, and the next map answers in full.
#[test]
fn a_panic_in_an_item_reaches_the_caller_and_the_pool_works_on() {
    let caught = std::panic::catch_unwind(|| par::indices(200,|i| if i == 137 { panic!("item {i}") } else { i }));
    let message = caught.expect_err("the item's panic").downcast::<String>().map(|s| *s).unwrap_or_default();
    assert_eq!(message,"item 137");
    assert_eq!(par::indices(200,|i| i),(0..200).collect::<Vec<_>>());
}
