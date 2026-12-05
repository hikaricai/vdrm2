use super::*;
use std::fmt::Write;

/// Orthographic diagram; the optical observer stays fixed when the diagram is orbited.
pub fn svg(s: &Scan, k: usize, yaw: i32) -> String {
    if yaw == -90 {
        let yaw = if s.cfg.reversed { 90. } else { -90. };
        scene(s, k, yaw, s.eye_elevation(), 3., 0., -55., true, true)
    } else {
        let (x, y) = if s.cfg.single {
            (130., 75.)
        } else if s.cfg.reversed {
            (-205., 0.)
        } else {
            (240., 100.)
        };
        scene(s, k, yaw as f32, 16., 1., x, y, true, true)
    }
}
#[allow(clippy::too_many_arguments)]
pub fn scene(
    s: &Scan,
    k: usize,
    yaw: f32,
    elev: f32,
    zoom: f32,
    px: f32,
    py: f32,
    trail: bool,
    envelope: bool,
) -> String {
    let f = &s.frames[k % s.frames.len()];
    let (sy, cy) = yaw.to_radians().sin_cos();
    let (se, ce) = elev.to_radians().sin_cos();
    let right = Vec3::new(cy, sy, 0.);
    let towards = Vec3::new(sy * ce, -cy * ce, se);
    let up = towards.cross(right);
    let screen = optics::led(&s.cfg);
    let focus = optics::image_point(&s.cfg, Vec3::X, screen.center);
    let scale = 1.15 * zoom;
    let proj = |p: Vec3| {
        let d = p - focus;
        let z = d.dot(towards);
        (
            510. + px + scale * d.dot(right),
            285. + py - scale * d.dot(up),
            z,
        )
    };
    let shape = |verts: &[Vec3], style: &str, closed: bool| {
        let mut path = String::new();
        let mut depth = 0.;
        for (i, &v) in verts.iter().enumerate() {
            let (x, y, z) = proj(v);
            depth += z;
            write!(path, "{}{x:.2},{y:.2}", if i == 0 { 'M' } else { 'L' }).unwrap();
        }
        if closed {
            path.push('Z')
        }
        (
            depth / verts.len() as f32,
            format!("<path d=\"{path}\" {style}/>"),
        )
    };
    let mut layers = Vec::new();
    for a in (-150..=300).step_by(50) {
        let v = a as f32;
        layers.push(shape(
            &[Vec3::new(v, -130., -215.), Vec3::new(v, 130., -215.)],
            "fill='none' stroke='#24333e'",
            false,
        ));
    }
    for a in (-100..=100).step_by(50) {
        let v = a as f32;
        layers.push(shape(
            &[Vec3::new(-150., v, -215.), Vec3::new(300., v, -215.)],
            "fill='none' stroke='#24333e'",
            false,
        ));
    }
    let mirrors = optics::mirrors(&s.cfg, f.phase);
    for (i, m) in mirrors.iter().enumerate() {
        let color = if (if s.cfg.single { i } else { i / 2 }) != f.pair {
            "#527080"
        } else if i % 2 == 0 {
            "#56dbcb"
        } else {
            "#82aaff"
        };
        layers.push(shape(
            &m.corners(),
            &format!("fill='{color}' fill-opacity='0.09' stroke='{color}' stroke-width='1.4'"),
            true,
        ));
    }
    let normal = if s.cfg.single {
        -mirrors[f.pair].normal
    } else {
        mirrors[2 * f.pair].normal
    };
    let virtual_corners = screen
        .corners()
        .map(|p| optics::image_point(&s.cfg, normal, p));
    let sweep = |p| {
        (0..=48)
            .map(move |i| {
                let a = (i as f32 / 24. - 1.) * std::f32::consts::PI / s.cfg.pairs as f32;
                optics::image_point(&s.cfg, Vec3::new(a.cos(), a.sin(), 0.), p)
            })
            .collect::<Vec<_>>()
    };
    let arc = sweep(screen.center);
    layers.push(shape(
        &arc,
        "id='centre-trajectory' fill='none' stroke='#ac92bf' stroke-dasharray='2 3'",
        false,
    ));
    let mut panel = shape(
        &screen.corners(),
        "fill='#111c2b' stroke='#d4ecfa' stroke-width='2.1'",
        true,
    );
    let du = screen.u * screen.width / SIDE as f32;
    let dv = screen.v * screen.height / SIDE as f32;
    let origin = screen.center - (screen.u * screen.width + screen.v * screen.height) * 0.5;
    for i in (8..SIDE).step_by(8) {
        let a = origin + du * i as f32;
        let b = origin + dv * i as f32;
        for e in [[a, a + dv * SIDE as f32], [b, b + du * SIDE as f32]] {
            panel.1 += &shape(&e, "fill='none' stroke='#293a4b' stroke-width='.6'", false).1
        }
    }
    panel.1.push_str("<g id='led-pixels'>");
    for p in &f.pixels {
        let a = origin + du * p.col as f32 + dv * p.row as f32;
        panel.1 += &shape(
            &[a, a + du, a + du + dv, a + dv],
            &format!("fill='{}'", COLORS[p.band]),
            true,
        )
        .1;
    }
    panel.1.push_str("</g>");
    layers.push(panel);
    let dot = |q: Vec3, band: usize| {
        let (x, y, z) = proj(q);
        (
            z,
            format!(
                "<rect class='virtual-pixel' x='{:.0}' y='{:.0}' width='1' height='1' fill='{}' shape-rendering='crispEdges'/>",
                x.floor(),
                y.floor(),
                COLORS[band]
            ),
        )
    };
    if trail {
        for &(q, b) in &s.cloud {
            layers.push(dot(q, b));
        }
    } else {
        for p in f.pixels.iter().filter(|p| p.visible) {
            layers.push(dot(p.q, p.band));
        }
    }
    layers.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut o = String::from(
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 1040 570' font-family='system-ui,sans-serif'><rect width='1040' height='570' fill='#101922'/><defs><clipPath id='world'><rect x='0' y='0' width='1040' height='520'/></clipPath></defs><g clip-path='url(#world)'>",
    );
    for (_, l) in layers {
        o += &l
    }
    if envelope {
        // The scheduled mirror pairs repeat this same sector each revolution.
        // Both end faces are limiting positions (not necessarily sampled frames).
        let corners = screen.corners();
        let end = arc.len() - 1;
        o.push_str("<g id='sweep-envelope' fill='none' stroke='#59d7ed' stroke-width='1.3' stroke-linejoin='round'>");
        for &j in &[0, end] {
            let face = corners.map(|c| sweep(c)[j]);
            for i in 0..4 {
                o += &shape(&[face[i], face[(i + 1) % 4]], "", false).1;
            }
        }
        for corner in corners {
            let edge = sweep(corner);
            o += &shape(&edge, "", false).1;
        }
        let half = 180. / s.cfg.pairs as f32;
        write!(o,"</g><text x='18' y='78' fill='#70e0f0' font-size='13'>青线：从 −{half:.0}° 扫到 +{half:.0}° 的虚屏边界</text>").unwrap();
    }
    o+=&shape(&virtual_corners,"id='virtual-screen' fill='none' stroke='#d8a0ff' stroke-width='1.8' stroke-dasharray='6 4'",true).1;
    let at_eye = towards.dot((s.cfg.observer - focus).normalize()) > 0.99999;
    if let Some(r) = &f.ray {
        let (first, second) = if s.cfg.reversed {
            (r.outer, r.inner)
        } else {
            (r.inner, r.outer)
        };
        let route = [r.eye, second, first, r.source];
        let single_route = [r.eye, first, r.source];
        o += &shape(
            if s.cfg.single { &single_route } else { &route },
            "fill='none' stroke='#ffcf69' stroke-width='1.6'",
            false,
        )
        .1;
        o += &shape(
            &[second, r.virtual_point],
            "fill='none' stroke='#dda7ff' stroke-dasharray='4 5'",
            false,
        )
        .1;
    }
    let tag = |p: Vec3, text: &str| {
        let (x, y, _) = proj(p);
        format!(
            "<text x='{x:.1}' y='{y:.1}' fill='#c7dce7' stroke='#101922' stroke-width='3' paint-order='stroke' font-size='13'>{text}</text>"
        )
    };
    // Fixed apparatus axes, independent of the rotor phase.
    let (lower_z, lower_height) = if s.cfg.reversed || s.cfg.single {
        (s.cfg.outer_z, s.cfg.outer_height)
    } else {
        (s.cfg.inner_z, s.cfg.inner_height)
    };
    let axis_origin = Vec3::Z * (lower_z - lower_height * 0.5);
    let (ox, oy, _) = proj(axis_origin);
    o += "<g id='apparatus-axes' stroke-linecap='round' stroke-linejoin='round' font-size='14' font-weight='600'>";
    for (dir, length, color, name) in [
        (Vec3::X, 80., "#ff8277", "+X"),
        (Vec3::Y, 80., "#7de5a0", "+Y"),
        (Vec3::Z, lower_height + 25., "#a2c6ff", "+Z"),
    ] {
        let (x, y, _) = proj(axis_origin + dir * length);
        let d = glam::Vec2::new(x - ox, y - oy);
        if d.length() < 12. {
            continue; // Looking along this axis: no readable projected arrow.
        }
        let along = d.normalize();
        let across = glam::Vec2::new(-along.y, along.x);
        let tip = glam::Vec2::new(x, y);
        let a = tip - 8. * along + 3.5 * across;
        let b = tip - 8. * along - 3.5 * across;
        let label = tip + 11. * along;
        write!(o, "<path d='M{ox:.2},{oy:.2}L{x:.2},{y:.2} M{:.2},{:.2}L{x:.2},{y:.2}L{:.2},{:.2}' fill='none' stroke='{color}' stroke-width='2'/>", a.x, a.y, b.x, b.y).unwrap();
        write!(o, "<text x='{:.2}' y='{:.2}' text-anchor='middle' dominant-baseline='middle' fill='{color}' stroke='#101922' stroke-width='3' paint-order='stroke'>{name}</text>", label.x, label.y).unwrap();
    }
    write!(o, "<circle cx='{ox:.2}' cy='{oy:.2}' r='3.2' fill='#ecf4fc' stroke='#101922'/><text x='{:.2}' y='{:.2}' fill='#ecf4fc' stroke='#101922' stroke-width='3' paint-order='stroke'>O</text></g>", ox - 11., oy + 17.).unwrap();
    o += &tag(screen.corners()[0] - screen.u * 6., "LED · 屏边 45°");
    o += &tag(virtual_corners[2] + screen.u * 6., "虚屏 · 90 × 90 mm");
    let (ex, ey, _) = proj(s.cfg.observer);
    if at_eye {
        write!(
            o,
            "<text x='18' y='27' font-size='14' fill='#c7dce7'>眼位视图 · 向下 {:.1}°</text>",
            s.eye_elevation()
        )
        .unwrap();
    } else if (25. ..1000.).contains(&ex) && (18. ..505.).contains(&ey) {
        let [l, r] = Scan::pupils(&s.cfg);
        o += &tag(l.observer, "● 左眼");
        o += &tag(r.observer, "● 右眼");
    } else if let Some(r) = &f.ray {
        let (x, y, _) = proj(if s.cfg.reversed { r.inner } else { r.outer });
        let dx = ex - x;
        let dy = ey - y;
        let t = ((if dx >= 0. { 950. } else { 25. } - x) / dx)
            .min((if dy >= 0. { 500. } else { 24. } - y) / dy);
        if (0. ..1.).contains(&t) {
            write!(
                o,
                "<text x='{:.1}' y='{:.1}' fill='#ffcf69' font-size='12'>至眼位</text>",
                x + t * dx,
                y + t * dy
            )
            .unwrap();
        }
    }
    let count = |bit| f.pixels.iter().filter(|p| p.eyes & bit != 0).count();
    let step = 360. / s.frames.len() as f32;
    let angle = |i: usize| {
        ((i as f32 * step + 360. * f.pair as f32 / s.cfg.pairs as f32 + 180.).rem_euclid(360.))
            - 180.
    };
    let mut phases: Vec<_> = s
        .frames
        .iter()
        .enumerate()
        .filter(|(_, g)| g.pair == f.pair)
        .map(|(i, g)| (angle(i), g.screen_visible))
        .collect();
    phases.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut ranges = Vec::new();
    for group in phases.chunk_by(|a, b| a.1 == b.1) {
        if group[0].1 {
            ranges.push(format!(
                "{:+.2}° 至 {:+.2}°",
                group[0].0,
                group.last().unwrap().0
            ));
        }
    }
    let visible = if ranges.is_empty() {
        "无".into()
    } else {
        ranges.join("；")
    };
    let mirror_name = if s.cfg.single { "镜片" } else { "镜对" };
    write!(o,"</g><path d='M0 520H1040' stroke='#304653'/><g fill='#aec6d4' font-size='14'><text x='18' y='543'>转子 {:.2}°　{mirror_name} #{} 当前 {:+.2}°　每步 {:.2}°　可见像素：左 {} / 右 {} / 并集 {}</text><text x='765' y='543'>黄线：光路　紫虚线：反向延长</text></g>",f.phase.to_degrees(),f.pair+1,angle(k%s.frames.len()),step,count(1u8),count(2u8),count(3u8)).unwrap();
    write!(o,"<text x='18' y='564' fill='#aec6d4' font-size='12'>屏幕可见转角：{visible}（假设 LED 全亮，至少一眼可见一部分）</text></svg>").unwrap();
    o
}
