use gcs_core::{
    drawing, graft, io, model::EntRef, program, semantics::GeometryRoles, solve, style::Presented,
    syntax,
};
use std::collections::BTreeMap;
use crate::common::linked::build;

fn good(src: &str) -> program::Elaborated {
    let e = build(src);
    assert!(e.ok(), "{:?}", e.diags);
    e
}
/// That `src` reads a name `comp` does not give.
fn not_given(src: &str, name: &str, comp: &str) {
    let e = build(src);
    let want = format!("`{name}`, which `{comp}` does not give");
    assert!(e.errors().any(|d| d.message.contains(&want)), "{want}: {:?}", e.diags);
}

/// What a component makes is read all through its body, handed on from it whatever it gives, and
/// named by a drawing, which shows what the model draws; a document names what it gives.
#[test]
fn what_is_not_given_is_read_inside_handed_on_and_drawn() {
    let component = "use std\ncomponent Part() gives (edge: line) { center := point\nfix((0, 0)) center\nedge := line(center, hint((10, 0)))\nfix((10, 0)) edge.p2 }\nin std.front {\np := Part()\n}\n";
    let e = good(component);
    for drawn in ["p.center", "p.edge.p1"] {
        assert!(e.map.entity_path(&e.sketch, drawn).is_some(), "{drawn}");
    }
    for suffix in [
        "fix((0, 0)) p.center",
        "in std.front {\nq := point hint((p.center.x, 0))\n}\n",
        "component Use(c: point) { fix((0, 0)) c }\nUse(p.center)",
        "leaked := {c: p.center}",
    ] {
        not_given(&format!("{component}{suffix}"), "center", "Part");
    }
    // read where it is written later, and handed on through another component
    good(
        "\
use std
component Use(c: point) { fix((0, 0)) c }
component Forward(c: point) { Use(c) }
component Owner() { Forward(kept)
kept := point }
in std.front {
Owner()
}
",
    );
    // and an instance handed on gives what its own component does
    let layout = |gives: &str| format!(
        "\
use std
component Layout() {gives} {{ p := point }}
component Use(g: group) {{ fix((0, 0)) g.p }}
component Owner() {{ Use(layout)
layout := Layout() }}
in std.front {{
Owner()
}}
");
    good(&layout("gives (p: point)"));
    not_given(&layout(""), "p", "Layout");
}

#[test]
fn what_is_not_given_is_none_through_instances_blocks_and_what_is_written_later() {
    good(
        "\
use std
component Cell() gives (p: point) { p := point
fix((0, 0)) p }
component Owner() { cell := Cell()
fix((0, 0)) cell.p.p }
".replace("fix((0, 0)) cell.p.p", "cell.p coincident std.origin").as_str(),
    );
    let doc = |rest: &str| format!("use std\n{rest}");
    not_given(&doc("in std.front {\nfix((0, 0)) x.kept.p\n}\n\
        component Child() gives (p: point) { p := point }\n\
        component Owner() { kept := Child() }\nin std.front {\nx := Owner()\n}\n"), "kept", "Owner");
    not_given(&doc("component Owner() { repeat 3 { p := point\nfix((0, 0)) p } }\n\
        in std.front {\nx := Owner()\nfix((0, 0)) x.p[1]\n}\n"), "p", "Owner");
    not_given(&doc("component Child() { p := point }\ncomponent Owner() { child := Child()\n\
        fix((0, 0)) child.p }\nin std.front {\nx := Owner()\n}\n"), "p", "Child");
    not_given(&doc("component Owner() { p := point }\nin std.front {\nx := Owner()\n\
        alias := {layout: x}\nfix((0, 0)) alias.layout.p\n}\n"), "p", "Owner");
}

/// **`private` is retired** (#2015): written before a declaration or past its name it is said once,
/// naming what says it now, and the declaration is read as it stands without it.  The word is a
/// name now.
#[test]
fn private_is_refused_with_what_to_write() {
    for (src, construction) in [
        ("private ax := line(p2: hint((10, 0)))", false),
        ("private construction ax := line(p2: hint((10, 0)))", true),
        ("construction private ax := line(p2: hint((10, 0)))", true),
        ("ax := private line(p2: hint((10, 0)))", false),
    ] {
        let src = format!("use std\nuse std.place (horizontal)\nin std.front {{\n{src}\nhorizontal ax\n}}\n");
        let (p, errs) = crate::common::parse(&src);
        let [err] = &errs[..] else { panic!("{src}: {errs:?}") };
        assert!(err.message.contains("`private` is retired") && err.message.contains("`gives (…)`"),
                "{}", err.message);
        assert_eq!(&src[err.span.lo as usize..err.span.hi as usize], "private");
        let e = program::elaborate(&p);
        assert!(e.diags.is_empty(), "{src}: {:?}", e.diags);
        let ax = e.map.ent_named("ax").unwrap();
        assert_eq!(e.sketch.roles_of(ax).construction, construction, "{src}");
    }
    good("use std\nuse std.place (horizontal)\nin std.front {\nprivate := line(p2: hint((10, 0)))\n\
          horizontal private\n}\n");
}

#[test]
fn semantic_instance_roles_do_not_escape_to_arguments_or_consumers() {
    let e = good(
        "\
use std
component Layout(c: point) gives (spoke: line) { spoke := line(c, hint((10, 0)))
c level(v) spoke.p2
c distance(10, along: u) spoke.p2
ring := radius(3) circle(center: c) }
in std.front {
borrowed := point
construction helper := Layout(borrowed)
plain := Layout(borrowed)
hole := radius(2) circle(center: helper.spoke.p2)
}
",
    );
    let role = |name| e.sketch.roles_of(e.map.ent_named(name).unwrap());
    assert_eq!(role("borrowed"), GeometryRoles::default());
    assert_eq!(role("hole"), GeometryRoles::default());
    assert_eq!(role("plain.spoke"), GeometryRoles::default());
    assert_eq!(role("plain.spoke.p2"), GeometryRoles::default());
    for name in ["helper.spoke", "helper.spoke.p2", "helper.ring"] {
        assert_eq!(
            role(name),
            GeometryRoles {
                construction: true,
                witness: None
            }
        );
    }
}

#[test]
fn roles_preserve_the_constraint_problem_and_round_trip() {
    let tagged = "\
use std
use std.place (horizontal)
in std.front {
construction ax := line(p2: hint((10, 0)))
fix((0, 0)) ax.p1
horizontal ax
length(10) ax
}
";
    let mut e = good(tagged);
    let plain = good(&tagged.replace("construction ", ""));
    assert_eq!(e.sketch.params.len(), plain.sketch.params.len());
    assert_eq!(e.sketch.constraints.len(), plain.sketch.constraints.len());
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let saved = io::dumps(&e.sketch, None);
    let restored = io::loads(&saved).unwrap();
    assert_eq!(restored.roles, e.sketch.roles);
    let mut lifted = program::to_program(&restored);
    let text = syntax::render_flat(&mut lifted).unwrap();
    let again = good(text);
    assert_eq!(again.sketch.roles, restored.roles);
    // a copy renumbers its points, so the roles are compared entity by entity
    let copied = graft::copy(&e.sketch, &[EntRef::line(0)]);
    assert_eq!(copied.roles.len(), e.sketch.roles.len());
    assert_eq!(copied.roles_of(EntRef::line(0)), e.sketch.roles_of(EntRef::line(0)));
    for (a, b) in copied.children(EntRef::line(0)).into_iter().zip(e.sketch.children(EntRef::line(0))) {
        assert_eq!(copied.roles_of(a), e.sketch.roles_of(b));
    }
    let mut destination = plain.sketch.clone();
    graft::paste(&mut destination, &copied, 20.0, 0.0);
    assert_eq!(
        destination.roles_of(EntRef::line(0)),
        GeometryRoles::default()
    );
    assert_eq!(
        destination.roles_of(EntRef::line(1)),
        e.sketch.roles_of(EntRef::line(0))
    );
}

#[test]
fn modifier_syntax_prints_and_invalid_uses_are_diagnosed() {
    let e = good(
        "\
use std
component Part() { construction guide := radius(4) circle
fix((0, 0)) guide.center }
in std.front {
construction p := Part()
}
",
    );
    // Printing a component call and declaration preserves the semantic prefix.
    for st in &e.program.component("Part").unwrap().body {
        if let syntax::StmtKind::Decl(_) = &st.kind {
            let mut text = String::new();
            syntax::write_stmt_to(&mut text, &st.kind).unwrap();
            assert!(text.starts_with("construction guide := circle"), "{text}");
        }
    }
    for src in [
        "construction n := 3",
        "construction repeat 2 { l := line }",
        "construction construction l := line",
    ] {
        assert!(!crate::common::parse(src).1.is_empty(), "{src}");
    }
}

/// A modifier written past the name is said to stand before it, once, and read where it belongs:
/// what reads the declaration finds it, in a `ring`'s body as anywhere (#318).
#[test]
fn a_modifier_past_the_name_is_said_alone() {
    let said = |src: &str| {
        let (p, errs) = crate::common::parse(src);
        let diags = program::elaborate(&p).diags;
        assert!(diags.is_empty(), "{src}: {diags:?}");
        errs.into_iter().map(|e| (e.message, e.span)).collect::<Vec<_>>()
    };
    for (kind, reads) in [
        ("construction line(std.origin, hint((10, 0)))", "length(10mm) sc\np := point hint((5, 1))\n\
            p distance(1mm, side: left) sc"),
        ("construction radius(3mm) circle", "fix((0, 0)) sc.center"),
        ("construction 5mm", "p := point hint((5, 1))\nstd.origin distance(sc) p"),
    ] {
        let word = kind.split(' ').next().unwrap();
        for open in ["", "ring 3 about std.origin as i {\n"] {
            let close = if open.is_empty() { "" } else { "}\n" };
            let src = format!("unit mm\nuse std\nin std.front {{\n{open}sc := {kind}\n{reads}\n{close}}}\n");
            let errs = said(&src);
            let [(message, span)] = &errs[..] else { panic!("{src}: {errs:?}") };
            assert!(message.contains(&format!("`{word} sc := …`")), "{message}");
            assert_eq!(&src[span.lo as usize..span.hi as usize], word);
        }
    }
}

fn sheet(e: &program::Elaborated, body: &str) -> Result<String, drawing::Error> {
    let doc = drawing::parse(&format!("sheet s {{ sketch v(m) at (30,30) {body} }}")).unwrap();
    let models = BTreeMap::from([(
        "m".into(),
        drawing::Model {
            sketch: &e.sketch,
            names: &e.map,
        },
    )]);
    drawing::render(&doc, &models, None)
}

#[test]
fn sheets_hide_construction_by_default_and_can_reveal_it_semantically() {
    let e = good("use std\ncomponent Part() { construction helper := line(hint((0, 0)), hint((10, 0)))\nfix((0, 0)) helper.p1\nfix((10, 0)) helper.p2 }\nin std.front {\np := Part()\n}\n");
    assert!(e.sketch.style_of(EntRef::line(0)).shown());
    let hidden = sheet(&e, "").unwrap();
    assert!(!hidden.contains("stroke-dasharray"), "{hidden}");
    let shown = sheet(
        &e,
        "style .construction { display: inline; color: #ab1234; dash: 12 3 2 3 }",
    )
    .unwrap();
    assert!(shown.contains("#ab1234"), "{shown}");
    assert!(
        shown.contains("12,3,2,3") || shown.contains("12 3 2 3"),
        "{shown}"
    );
    assert!(sheet(&e, "style m.p.helper { display: inline }").is_ok());
    assert!(e.sketch.style_of(EntRef::line(0)).shown());
}

/// **`centerline` is retired** (#76, [0.354]): written before a declaration, before or after its
/// name, it is said once with what to write instead, and the declaration is read as it stands
/// without it; a drawing's `.centerline` is refused too, where it would style nothing.  The word is
/// a name now.
#[test]
fn centerline_is_refused_with_what_to_write() {
    for (src, construction) in [
        ("construction centerline ax := line(p2: hint((10, 0)))", true),
        ("centerline construction ax := line(p2: hint((10, 0)))", true),
        ("centerline ax := line(p2: hint((10, 0)))", false),
        ("ax := centerline line(p2: hint((10, 0)))", false),
    ] {
        let src = format!("use std\nuse std.place (horizontal)\nin std.front {{\n{src}\nhorizontal ax\n}}\n");
        let (p, errs) = crate::common::parse(&src);
        let [err] = &errs[..] else { panic!("{src}: {errs:?}") };
        assert!(err.message.contains("`centerline` is retired")
            && err.message.contains("`construction ax := …`"), "{}", err.message);
        let e = program::elaborate(&p);
        assert!(e.diags.is_empty(), "{src}: {:?}", e.diags);
        let ax = e.map.ent_named("ax").unwrap();
        assert_eq!(e.sketch.roles_of(ax).construction, construction, "{src}");
    }
    good("use std\nuse std.place (horizontal)\nin std.front {\ncenterline := line(p2: hint((10, 0)))\n\
          horizontal centerline\n}\n");
    let err = drawing::parse("sheet s { style .centerline { dash: 12 3 2 3 } }").unwrap_err();
    assert!(err.message.contains("`.centerline` is retired"), "{}", err.message);
}

#[test]
fn bolt_pattern_gives_its_holes() {
    let e = good(gcs_core::examples::source("solid_flange").unwrap());
    assert!(e.map.entity_path(&e.sketch, "pattern.hole[0]").is_some());
    let hole = e.map.entity_path(&e.sketch, "pattern.hole[0]").unwrap();
    assert_eq!(e.sketch.roles_of(hole), GeometryRoles::default());
    assert!(
        e.sketch
            .roles_of(EntRef::point(e.sketch.circles[hole.i()].center as usize))
            .construction
    );
    assert_eq!(
        e.sketch.roles_of(e.map.ent_named("std.origin").unwrap()),
        GeometryRoles::default()
    );
}

#[test]
fn removing_a_unary_constraint_and_updating_hints_preserve_modifiers() {
    let e = good("use std\nin std.front {\nconstruction guide := radius(4) circle hint(r: 4)\n}\n");
    let cid = e.sketch.user_constraints()[0].id;
    let changed = gcs_core::edit::remove(&e, &e.program, &e.sketch, &[], &[cid]);
    assert!(changed.refused.is_none(), "{:?}", changed.refused);
    let again = good(&changed.text);
    assert!(again.sketch.roles_of(EntRef::circle(0)).construction);
    let e = good("use std\nin std.front {\nconstruction helper := point hint((1, 2))\n}\n");
    let mut moved = e.sketch.clone();
    moved.params[0].value = 7.0;
    let changed = gcs_core::edit::commit_seeds(&e, &moved, &e.program);
    assert!(changed.text.contains("construction helper := point"));
    assert_eq!(good(&changed.text).sketch.point_xy(0), (7.0, 2.0));
}

#[test]
fn a_point_not_given_is_no_curves_output() {
    not_given(
        "component Hidden(u: Angle) { p := point(x: cos(u), y: sin(u)) }\n\
                   c := trace(Hidden(u: 0deg).p over u in (0deg, 360deg))",
        "p", "Hidden",
    );
}

#[test]
fn tagged_chains_preserve_the_roles_of_borrowed_links() {
    let e = good("\
use std
in std.front {
borrowed := line(hint((0, 0)), hint((10, 0)))
construction profile := borrowed -> (end := line(borrowed.p2, hint((10, 10))))
}
");
    assert!(
        !e.sketch
            .roles_of(e.map.ent_named("borrowed").unwrap())
            .construction
    );
    assert!(
        e.sketch
            .roles_of(e.map.ent_named("end").unwrap())
            .construction
    );
}

/// An edit at the root states nothing of a name a component does not give: it says so, and what to
/// write.
#[test]
fn an_edit_reads_no_name_that_is_not_given() {
    for (gives, allowed) in [("", false), ("gives (p: point)", true)] {
        let mut e = good(&format!("use std\ncomponent Part() {gives} {{ p := point\nfix((0, 0)) p }}\n\
                                   in std.front {{\npart := Part()\n}}\n"));
        let mut changed = e.sketch.clone();
        let tip = changed.point(10.0, 0.0, false, "tip");
        changed.line(0, tip);
        let result = gcs_core::edit::reconcile(&mut e, &changed);
        if allowed {
            assert!(result.refused.is_none(), "{:?}", result.refused);
            good(&result.text);
        } else {
            let said = result.refused.as_deref().unwrap_or_default();
            assert!(said.contains("`Part` does not give"), "{result:?}");
        }
    }
}
