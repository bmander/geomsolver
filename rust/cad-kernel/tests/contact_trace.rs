//! A station's contact curve and the sheet of them (`brep::swept::trace`), on the torus rolled
//! about a skew axis through a post: the admitted small fixture, whose sections are circles a
//! test can sample exactly, so the tracer is checked without a kernel and in seconds.

use cad_kernel::swept::trace::{Charted,Grid,charted,marked,
    pinned,sheared,torn};

/// The configured gear's sheet failed its fit at the root fillet, in the blank, because one
/// column in the margin leapt a turn round into a far corner's fan on its last row: the fit's
/// chord-length parameters are averaged over the columns, so that row moved every row's
/// (docs/native-hypoid-plan.md). A sheet's rows stop before such a leap outside the
/// blank; a row holding a contact in the blank is never trimmed.
#[test]
fn a_sheet_keeps_its_rows_only_while_the_margin_is_one_chart() {
    let steady = |n: usize| (0..n).map(|r| 0.01*r as f64).collect::<Vec<f64>>();
    let mut times = vec![steady(8),steady(8),steady(8)];
    let mut within = vec![vec![false;8];3];
    within[1][2] = true; within[1][4] = true;
    let reached = [false,true,false];
    let rows = |times: &[Vec<f64>],within: &[Vec<bool>]| charted(times,within,&reached).rows;
    assert_eq!(rows(&times,&within),[0,7]);
    // A leap into the last row of one column, as the gear's last station took: that row goes.
    times[2][7] = 3.2;
    assert_eq!(rows(&times,&within),[0,6]);
    // One two rows out, before the first row in the blank: those rows go too.
    times[0][0] = -2.;
    assert_eq!(rows(&times,&within),[1,6]);
    times[0][1] = -2.;
    assert_eq!(rows(&times,&within),[2,6]);
    // A leap between rows in the blank stays for the chart contract to refuse.
    times[1][3] = 1.5;
    assert_eq!(rows(&times,&within),[2,6]);
    // A sheet with no contact in the blank keeps every row.
    assert_eq!(charted(&times,&vec![vec![false;8];3],&[false;3]),Charted {rows:[0,7],columns:[0,2]});
}

/// **A margin column leaping beside the blank costs the sheet that column, not its rows** (#904
/// A4): a margin column's curve leaps into a far corner's fan a row nearer the blank with each
/// column further out, and trimmed back to before a leap on the row past the blank's last, every
/// column's rows would stop in the blank, the sheet's edge there however far its margins grow —
/// where the grid of stations happens to put a row. Outside the columns holding the blank, a column
/// leaping anywhere from the blank's first row to the row past its last goes instead, with those
/// beyond it, where one holding none is left at that side; else that side keeps its columns and the
/// rows are trimmed as before.
#[test]
fn a_margin_column_leaping_beside_the_blank_is_dropped_rather_than_the_rows() {
    let steady = |n: usize| (0..n).map(|r| 0.01*r as f64).collect::<Vec<f64>>();
    let mut times = vec![steady(8);6];
    let mut within = vec![vec![false;8];6];
    within[2][2] = true; within[2][4] = true;
    let mut reached = [false,false,true,false,false,false];
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,7],columns:[0,5]});
    // column 4 leaps on the row past the blank's last: it and column 5 go, every row stays
    times[4][5] = 3.2;
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,7],columns:[0,3]});
    // a leap further out still trims the rows, as before
    times[3][6] = 3.2;
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,5],columns:[0,3]});
    // column 0 leaps beside the blank's rows, before the blank's columns: it goes
    times[0][3] = -3.;
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,5],columns:[1,3]});
    // a column whose station reached the blank holds it, though no row of it is in it: dropping
    // column 4 would leave no column out of the blank at that side, so that side keeps its columns
    // and the rows stop in the blank, for the margins to be widened
    reached[3] = true;
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,4],columns:[1,5]});
    // nor is a column holding the blank ever dropped
    reached[3] = false; times[3][6] = 0.06;
    times[2][5] = 3.2;
    assert_eq!(charted(&times,&within,&reached),Charted {rows:[0,4],columns:[1,3]});
}

/// **Rows a leap pins in the blank are leaned clear of it** (#904): where the blank's edge crosses
/// the stations obliquely and each column holding it leaps a fixed walk past its own edge (a convex
/// corner of the cutter, its fan), the edge and the corner cross the stations alike, and rows at
/// one walk length in every column are past the blank in one column and past the corner in
/// another: trimmed at the first leap, they stop in the blank (`pinned`), however far the margins
/// grow. Leaned by the slope of the edge (`sheared`), each column's rows leave the blank on one
/// row and meet the corner on another, and the rows kept run from the one to before the other.
#[test]
fn rows_pinned_by_an_oblique_corner_are_leaned_clear_of_it() {
    // forty stations over a fifth of a radian; the blank held from walk 1 to an edge falling from
    // 8 to 5 across them, each column leaping 1.5 past its edge
    let columns = 40;
    let angles: Vec<f64> = (0..columns).map(|c| 1.+0.2*c as f64/(columns-1) as f64).collect();
    let edge = |a: f64| 8.-15.*(a-1.);
    let reached = vec![true;columns];
    // the columns read at rows x = -3 … 12, a tenth apart, each at walk length x + slope (a − 1.1)
    let read = |slope: f64| {
        let taus: Vec<f64> = (0..=150).map(|r| -3.+0.1*r as f64).collect();
        let walk = |x: f64,a: f64| x+slope*(a-1.1);
        let times: Vec<Vec<f64>> = angles.iter().map(|&a| taus.iter().map(|&x| {
            let t = walk(x,a); if t < edge(a)+1.5 { 0.01*t } else { 3. } }).collect()).collect();
        let within: Vec<Vec<bool>> = angles.iter().map(|&a| taus.iter().map(|&x| {
            let t = walk(x,a); t > 1. && t < edge(a) }).collect()).collect();
        (taus,times,within)
    };
    let (taus,times,within) = read(0.);
    let level = charted(&times,&within,&reached);
    assert!(pinned(&within,level),"the rows kept at one walk length stop in the blank: {level:?}");
    // the slope of the edge, to the scan's step (the span of walk over the span of angle, 75 a
    // radian here, over 200)
    let slope = sheared(&angles,&taus,&times,&within,&reached).expect("a lean clears the leaps");
    assert!((slope+15.).abs() <= 75./200.,"leaned {slope} a radian against the edge's -15");
    let (taus,times,within) = read(slope);
    let leaned = charted(&times,&within,&reached);
    assert!(!pinned(&within,leaned),"leaned, the rows kept leave the blank: {leaned:?}");
    let held = (0..taus.len()).filter(|&r| within.iter().any(|c| c[r])).max().unwrap();
    assert!(leaned.rows[1] > held,"a row past the blank's last is kept: {leaned:?}, the blank's last {held}");
    // with no leap there is nothing to lean by
    let steady: Vec<Vec<f64>> = times.iter().map(|c| c.iter().map(|_| 0.).collect()).collect();
    assert_eq!(sheared(&angles,&taus,&steady,&within,&reached),None);
}

/// **A margin column torn beside the blank leans the rows as a pinned one does** (#904): the last
/// station holding the blank holds it on few rows, and the one past it, which holds none, leaps on a
/// row the blank still holds in the columns before. No row is trimmed in the blank, so none is
/// pinned, and the column cannot go, the sheet having no other outside the blank there: it was kept,
/// and every column past it, and the fit ran through its leap (the 27-tooth hypoid gear's, folded
/// where its contacts lie flat). Leaned, the rows leave the blank before any kept column leaps.
#[test]
fn rows_a_torn_margin_would_leap_on_are_leaned_clear_of_it() {
    // the blank's edge falls across the stations and ends at the thirtieth of forty; past it the
    // stations miss the blank, and every column from there on leaps 1.5 past where its edge would be
    let columns = 40;
    let angles: Vec<f64> = (0..columns).map(|c| 1.+0.2*c as f64/(columns-1) as f64).collect();
    let edge = |a: f64| 8.-15.*(a-1.);
    let reached: Vec<bool> = (0..columns).map(|c| c < 30).collect();
    let read = |slope: f64| {
        let taus: Vec<f64> = (0..=150).map(|r| -3.+0.1*r as f64).collect();
        let walk = |x: f64,a: f64| x+slope*(a-1.1);
        let times: Vec<Vec<f64>> = (0..columns).map(|c| taus.iter().map(|&x| {
            let t = walk(x,angles[c]); if c < 30 || t < edge(angles[c])+1.5 { 0.01*t } else { 3. } }).collect()).collect();
        let within: Vec<Vec<bool>> = (0..columns).map(|c| taus.iter().map(|&x| {
            let t = walk(x,angles[c]); c < 30 && t > 1. && t < edge(angles[c]) }).collect()).collect();
        (taus,times,within)
    };
    let leaping = |times: &[Vec<f64>],within: &[Vec<bool>]| -> usize {
        let Charted {rows:[r0,r1],columns:[c0,c1]} = charted(times,within,&reached);
        assert!(c1 > 29,"a column outside the blank is kept");
        times[c0..=c1].iter().filter(|t| t[r0..=r1].windows(2).any(|w| (w[1]-w[0]).abs() > 1.)).count()
    };
    let (taus,times,within) = read(0.);
    assert!(!pinned(&within,charted(&times,&within,&reached)),"no row is trimmed in the blank");
    assert!(torn(&times,&within,&reached),"the column past the blank leaps on a row it holds");
    assert!(leaping(&times,&within) > 0,"level, the sheet runs through the leaps");
    let slope = sheared(&angles,&taus,&times,&within,&reached).expect("a lean clears the leaps");
    let (_,times,within) = read(slope);
    assert!(!torn(&times,&within,&reached),"leaned {slope} a radian, the margin is whole");
    assert_eq!(leaping(&times,&within),0,"leaned, no kept column leaps on a kept row");
}

/// A sheet held to a tolerance withholds the middles of its
/// cells' sides as well as their centres, and is refined where they miss. A contact in the middle
/// of a column's step between two rows marks those rows, one in the middle of a row's step marks
/// those columns, and a centre whose sides are both clear marks both; the grid splits what is
/// marked at the withheld coordinate, and grades so no interval is more than twice its neighbour.
#[test]
fn a_sheet_is_refined_where_its_withheld_contacts_miss() {
    // Rows 0..=4 and columns 0..=3: sites in half steps.
    let sites = [[1,0],[1,2],[3,1],[5,5],[7,3],[2,5]];
    let over = [true,false,false,true,false,false];
    // A side down column 0 between rows 0 and 1 marks row interval 0; the centre (5,5) of cell
    // (2,2), whose sides were clear, marks row interval 2 and column interval 2.
    assert_eq!(marked(&sites,&over,5,4),(vec![true,false,true,false],vec![false,false,true]));
    // A side across row 1 between columns 2 and 3 marks column interval 2 alone, and a centre in a
    // row a side has marked adds nothing.
    let over = [true,false,false,false,false,true];
    assert_eq!(marked(&sites,&over,5,4),(vec![true,false,false,false],vec![false,false,true]));
    let sites = [[1,0],[1,1]];
    assert_eq!(marked(&sites,&[true,true],2,2),(vec![true],vec![false]));

    let even = |n: usize| -> (Vec<f64>,Vec<f64>) { ((0..n).map(|i| i as f64).collect(),(0..n-1).map(|i| i as f64+0.5).collect()) };
    let ((rows,row_mids),(columns,column_mids)) = (even(5),even(4));
    let grid = Grid {rows,row_mids,columns,column_mids};
    // The withheld coordinate becomes a node, and each half gets its own middle.
    let once = grid.refined(&[false,true,false,false],&[false,false,false]);
    assert_eq!(once.rows,vec![0.,1.,1.5,2.,3.,4.]);
    assert_eq!(once.row_mids,vec![0.5,1.25,1.75,2.5,3.5]);
    assert_eq!((once.columns.clone(),once.column_mids.clone()),(grid.columns.clone(),grid.column_mids.clone()));
    // Split again, the quarter intervals would sit beside whole ones: the neighbours split too.
    let twice = once.refined(&[false,true,false,false,false],&[false;3]);
    assert_eq!(twice.rows,vec![0.,0.5,1.,1.25,1.5,2.,3.,4.]);
    for w in twice.rows.windows(3) { assert!((w[2]-w[1]) <= 2.*(w[1]-w[0])+1e-12 && (w[1]-w[0]) <= 2.*(w[2]-w[1])+1e-12,"{w:?}"); }
    assert_eq!(twice.row_mids.len(),twice.rows.len()-1);
    // Nothing marked, nothing moves.
    assert_eq!(grid.refined(&[false;4],&[false;3]),grid);
}
