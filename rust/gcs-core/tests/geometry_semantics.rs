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
fn private_error(src: &str) {
    let e = build(src);
    assert!(!e.ok());
    assert!(
        e.errors().any(|d| d.message.contains("private member")),
        "{:?}",
        e.diags
    );
}

#[test]
fn private_names_work_locally_but_not_through_external_paths() {
    let component = "use std\ncomponent Part() { private center := point\nfix((0, 0)) center\npublic := line(center, hint((10, 0)))\nfix((10, 0)) public.p2 }\nin std.front {\np := Part()\n}\n";
    let e = good(component);
    assert!(e.map.entity_path(&e.sketch, "p.center").is_none());
    assert!(e.map.entity_path(&e.sketch, "p.public.p1").is_some());
    for suffix in [
        "fix((0, 0)) p.center",
        "use std\nin std.front {\nq := point hint((p.center.x, 0))\n}\n",
        "component Use(c: point) { fix((0, 0)) c }\nUse(p.center)",
        "leaked := {c: p.center}",
    ] {
        private_error(&format!("{component}{suffix}"));
    }
    // Visibility is independent of privacy.
    let center = e.map.ent_named("p.center").unwrap();
    assert_eq!(e.sketch.roles_of(center), GeometryRoles::default());
}

#[test]
fn private_geometry_can_be_explicitly_passed_and_forwarded() {
    good(
        "\
use std
component Use(c: point) { fix((0, 0)) c }
component Forward(c: point) { Use(c) }
component Owner() { Forward(secret)
private secret := point }
in std.front {
Owner()
}
",
    );
    good(
        "\
use std
component Layout() { p := point }
component Use(g: group) { fix((0, 0)) g.p }
component Owner() { Use(layout)
private layout := Layout() }
in std.front {
Owner()
}
",
    );
    private_error(
        "\
use std
component Layout() { private p := point }
component Use(g: group) { fix((0, 0)) g.p }
component Owner() { Use(layout)
private layout := Layout() }
in std.front {
Owner()
}
",
    );
}

#[test]
fn privacy_survives_nested_instances_repetition_and_forward_references() {
    good(
        "\
use std
component Cell() { private p := point
fix((0, 0)) p }
component Owner() { private cell := Cell() }
in std.front {
Owner()
}
",
    );
    private_error(
        "\
use std
in std.front {
fix((0, 0)) x.hidden.p
}
component Child() { p := point }
component Owner() { private hidden := Child() }
in std.front {
x := Owner()
}
",
    );
    private_error(
        "\
use std
component Owner() { repeat 3 { private p := point
fix((0, 0)) p } }
in std.front {
x := Owner()
fix((0, 0)) x.p[1]
}
",
    );
    private_error(
        "\
use std
component Child() { private p := point }
component Owner() { child := Child()
fix((0, 0)) child.p }
in std.front {
x := Owner()
}
",
    );
    private_error(
        "\
use std
component Owner() { private p := point }
in std.front {
x := Owner()
alias := {layout: x}
fix((0, 0)) alias.layout.p
}
",
    );
}

#[test]
fn semantic_instance_roles_do_not_escape_to_arguments_or_consumers() {
    let e = good(
        "\
use std
component Layout(c: point) { spoke := line(c, hint((10, 0)))
c level(v) spoke.p2
c distance(10, along: u) spoke.p2
ring := radius(3) circle(center: c) }
in std.front {
borrowed := point
private construction helper := Layout(borrowed)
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
private construction ax := line(p2: hint((10, 0)))
fix((0, 0)) ax.p1
horizontal ax
length(10) ax
}
";
    let mut e = good(tagged);
    let plain = good(&tagged.replace("private construction ", ""));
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
component Part() { private construction guide := radius(4) circle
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
            assert!(text.starts_with("private construction guide := circle"), "{text}");
        }
    }
    for src in [
        "private ground p",
        "construction n := 3",
        "construction repeat 2 { l := line }",
        "private private p := point",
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
        ("private point", "fix((0, 0)) sc"),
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
    let e = good("use std\ncomponent Part() { private construction helper := line(hint((0, 0)), hint((10, 0)))\nfix((0, 0)) helper.p1\nfix((10, 0)) helper.p2 }\nin std.front {\np := Part()\n}\n");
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
    assert!(sheet(&e, "style m.p.helper { display: inline }").is_err());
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
fn bolt_pattern_exposes_holes_and_keeps_its_layout_and_cutters_private() {
    let e = good(gcs_core::examples::source("solid_flange").unwrap());
    assert!(e.map.entity_path(&e.sketch, "pattern.hole[0]").is_some());
    assert!(e
        .map
        .entity_path(&e.sketch, "pattern.layout.v[0]")
        .is_none());
    assert!(e.map.entity_path(&e.sketch, "pattern.drill[0]").is_none());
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
    let e = good("use std\nin std.front {\nprivate construction guide := radius(4) circle hint(r: 4)\n}\n");
    let cid = e.sketch.user_constraints()[0].id;
    let changed = gcs_core::edit::remove(&e, &e.program, &e.sketch, &[], &[cid]);
    assert!(changed.refused.is_none(), "{:?}", changed.refused);
    let again = good(&changed.text);
    assert!(again.sketch.roles_of(EntRef::circle(0)).construction);
    assert!(again.map.entity_path(&again.sketch, "guide").is_none());
    let e = good("use std\nin std.front {\nprivate construction helper := point hint((1, 2))\n}\n");
    let mut moved = e.sketch.clone();
    moved.params[0].value = 7.0;
    let changed = gcs_core::edit::commit_seeds(&e, &moved, &e.program);
    assert!(changed.text.contains("private construction helper := point"));
    assert_eq!(good(&changed.text).sketch.point_xy(0), (7.0, 2.0));
}

#[test]
fn private_points_cannot_be_selected_as_an_anonymous_curve_output() {
    private_error(
        "component Hidden(u: Angle) { private p := point(x: cos(u), y: sin(u)) }\n\
                   c := trace(Hidden(u: 0deg).p over u in (0deg, 360deg))",
    );
}

#[test]
fn tagged_chains_preserve_the_roles_of_borrowed_links() {
    let e = good("\
use std
in std.front {
borrowed := line(hint((0, 0)), hint((10, 0)))
private construction profile := borrowed -> (end := line(borrowed.p2, hint((10, 10))))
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
    assert!(e.map.entity_path(&e.sketch, "profile").is_none());
}

#[test]
fn editor_does_not_publish_a_component_private_name_into_root_source() {
    for (source, allowed) in [
        ("use std\ncomponent Part() { private p := point\nfix((0, 0)) p }\nin std.front {\npart := Part()\n}\n", false),
        ("use std\nin std.front {\nprivate p := point\n}\n", true),
        ("use std\ncomponent Part() { p := point\nfix((0, 0)) p }\nin std.front {\nprivate part := Part()\n}\n", true),
    ] {
        let mut e = good(source);
        let mut changed = e.sketch.clone();
        let tip = changed.point(10.0, 0.0, false, "tip");
        changed.line(0, tip);
        let result = gcs_core::edit::reconcile(&mut e, &changed);
        if allowed {
            assert!(result.refused.is_none(), "{:?}", result.refused);
            good(&result.text);
        } else {
            assert!(
                result
                    .refused
                    .as_ref()
                    .is_some_and(|s| s.contains("private")),
                "{result:?}"
            );
        }
    }
}
