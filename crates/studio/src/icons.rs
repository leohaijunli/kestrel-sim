//! Small original line icons. Render once at high resolution so the same
//! controls have consistent shapes on Windows and Linux without an icon font.
use crate::{Msg, BLUE};
use iced::{
    widget::{button, container, row, text},
    Background, Theme,
};
use iced::{
    widget::{image, image::Handle},
    Color, Element,
};
use std::{cell::RefCell, collections::HashMap};
use tiny_skia::{FillRule, LineCap, LineJoin, Paint, PathBuilder, Pixmap, Stroke, Transform};

pub const GREEN: Color = iced::color!(0x51dbab);
pub const GOLD: Color = iced::color!(0xffbe67);
pub const RED: Color = iced::color!(0xff8580);
pub const LILAC: Color = iced::color!(0xb59aff);
pub const TEAL: Color = iced::color!(0x53d7dc);

#[derive(Copy, Clone, Debug, Hash, PartialEq, Eq)]
pub enum Icon {
    Logo,
    Overview,
    Sim,
    Replay,
    Weather,
    Aircraft,
    Controls,
    Camera,
    Cube,
    Orbit,
    Graph,
    Chip,
    Link,
    Route,
    Film,
    Target,
    Gauge,
    Layers,
    Sun,
    Cloud,
    Mist,
    Rain,
    Folder,
    Compass,
    Power,
    Save,
    Undo,
    Close,
    Start,
    Stop,
    Check,
    Alert,
    Info,
    Globe,
    Down,
    Right,
    Arrow,
    Clock,
}
type Cache = HashMap<(Icon, [u8; 4]), Handle>;
thread_local! {static ICONS: RefCell<Cache> = RefCell::new(HashMap::new());}

pub fn icon(kind: Icon, color: Color, size: u16) -> Element<'static, Msg> {
    let key = (kind, color.into_rgba8());
    let handle = ICONS.with(|items| {
        items
            .borrow_mut()
            .entry(key)
            .or_insert_with(|| draw(kind, key.1))
            .clone()
    });
    image(handle).width(size).height(size).into()
}

// The same visual identity follows a page from menus to its heading.
pub const PAGES: [(Icon, Color); 16] = [
    (Icon::Overview, BLUE),
    (Icon::Controls, TEAL),
    (Icon::Globe, TEAL),
    (Icon::Cube, BLUE),
    (Icon::Graph, BLUE),
    (Icon::Chip, BLUE),
    (Icon::Gauge, GOLD),
    (Icon::Link, GOLD),
    (Icon::Route, GOLD),
    (Icon::Weather, TEAL),
    (Icon::Replay, GOLD),
    (Icon::Camera, LILAC),
    (Icon::Film, LILAC),
    (Icon::Target, BLUE),
    (Icon::Orbit, BLUE),
    (Icon::Sim, TEAL),
];

pub fn title(page: usize, label: &'static str) -> Element<'static, Msg> {
    let (glyph, tint) = PAGES[page];
    let tile = container(icon(glyph, tint, 23))
        .padding(6)
        .style(move |_: &Theme| {
            container::Style::default()
                .background(tint.scale_alpha(0.12))
                .border(iced::Border::default().rounded(8))
        });
    row![tile, text(label).size(24)]
        .align_y(iced::Center)
        .spacing(11)
        .into()
}

pub fn heading(label: &'static str, glyph: Icon, tint: Color) -> Element<'static, Msg> {
    row![icon(glyph, tint, 18), text(label).size(16).color(tint)]
        .spacing(8)
        .align_y(iced::Center)
        .into()
}

pub fn tinted(active: bool, tint: Color, status: button::Status) -> button::Style {
    let mut style = crate::toolbar::subtle(active, status);
    let alpha = match status {
        button::Status::Hovered => 0.23,
        button::Status::Pressed => 0.29,
        _ if active => 0.15,
        _ => 0.0,
    };
    style.background = Some(Background::Color(tint.scale_alpha(alpha)));
    if active {
        style.text_color = tint;
    }
    style
}

// Tabs share selection, hover and press states. Presets use the same controls
// without a persistent highlight because their values can be edited individually.
pub fn tab(
    label: &'static str,
    glyph: Option<Icon>,
    tint: Color,
    active: bool,
    msg: Msg,
) -> Element<'static, Msg> {
    let mut content = row![].align_y(iced::Center).spacing(7);
    if let Some(glyph) = glyph {
        content = content.push(icon(glyph, tint, 17));
    }
    button(content.push(text(label).size(14)))
        .padding([8, 10])
        .style(move |_, s| {
            let mut style = tinted(active, tint, s);
            if !active && matches!(s, button::Status::Active) {
                style.background = Some(Background::Color(iced::color!(0x1b293a)));
            }
            style.border = style.border.width(1).color(if active {
                tint.scale_alpha(0.72)
            } else {
                tint.scale_alpha(0.19)
            });
            style
        })
        .on_press(msg)
        .into()
}

fn draw(kind: Icon, [r, g, b, a]: [u8; 4]) -> Handle {
    use Icon::*;
    let mut map = Pixmap::new(72, 72).unwrap();
    let mut paint = Paint::default();
    paint.set_color_rgba8(r, g, b, a);
    let stroke = Stroke {
        width: 1.85,
        line_cap: LineCap::Round,
        line_join: LineJoin::Round,
        ..Stroke::default()
    };
    let t = Transform::from_scale(3., 3.);
    let mut path = PathBuilder::new();
    let mut filled = false;
    let line = |path: &mut PathBuilder, points: &[(u8, u8)]| {
        let (x, y) = points[0];
        path.move_to(x as f32, y as f32);
        for &(x, y) in &points[1..] {
            path.line_to(x as f32, y as f32);
        }
    };
    macro_rules! lines { ($($pts:expr),+ $(,)?) => {{ $(line(&mut path,&$pts);)+ }} }
    match kind {
        Logo => {
            lines!([
                (1, 6),
                (23, 2),
                (15, 22),
                (11, 13),
                (20, 5),
                (8, 11),
                (1, 6)
            ]);
            filled = true;
        }
        Overview => {
            for (x, y) in [(3., 3.), (14., 3.), (3., 14.), (14., 14.)] {
                path.push_rect(tiny_skia::Rect::from_xywh(x, y, 7., 7.).unwrap());
            }
        }
        Sim => {
            lines!([(7, 7), (17, 17)], [(7, 17), (17, 7)]);
            for (x, y) in [(5., 5.), (19., 5.), (5., 19.), (19., 19.)] {
                path.push_circle(x, y, 3.);
            }
        }
        Replay => {
            path.push_circle(12., 12., 9.5);
            lines!([(10, 8), (16, 12), (10, 16), (10, 8)]);
        }
        Weather => {
            path.move_to(3., 8.);
            path.line_to(14., 8.);
            path.cubic_to(19., 8., 17., 1., 13., 4.);
            path.move_to(4., 12.);
            path.line_to(18., 12.);
            path.cubic_to(23., 12., 22., 6., 20., 7.);
            path.move_to(3., 16.);
            path.line_to(13., 16.);
            path.cubic_to(18., 16., 16., 23., 12., 20.);
        }
        Aircraft => lines!([
            (12, 2),
            (14, 5),
            (14, 10),
            (22, 14),
            (22, 16),
            (14, 14),
            (14, 18),
            (17, 21),
            (12, 20),
            (7, 21),
            (10, 18),
            (10, 14),
            (2, 16),
            (2, 14),
            (10, 10),
            (10, 5),
            (12, 2)
        ]),
        Controls => {
            for (x, y) in [(8., 5.), (16., 12.), (10., 19.)] {
                path.move_to(2., y);
                path.line_to(x - 2., y);
                path.move_to(x + 2., y);
                path.line_to(22., y);
                path.push_circle(x, y, 2.2);
            }
        }
        Camera => {
            path.push_circle(12., 13., 4.);
            lines!([
                (2, 7),
                (7, 7),
                (9, 4),
                (15, 4),
                (17, 7),
                (22, 7),
                (22, 20),
                (2, 20),
                (2, 7)
            ]);
        }
        Cube => lines!(
            [
                (12, 2),
                (21, 7),
                (21, 17),
                (12, 22),
                (3, 17),
                (3, 7),
                (12, 2)
            ],
            [(3, 7), (12, 12), (21, 7)],
            [(12, 12), (12, 22)]
        ),
        Orbit => {
            path.push_circle(12., 12., 2.);
            for sign in [-1., 1.] {
                path.move_to(12. - 8. * sign, 4.);
                path.cubic_to(
                    12. - 3. * sign,
                    -1.,
                    12. + 14. * sign,
                    16.,
                    12. + 8. * sign,
                    20.,
                );
                path.cubic_to(
                    12. + 3. * sign,
                    25.,
                    12. - 14. * sign,
                    8.,
                    12. - 8. * sign,
                    4.,
                );
            }
        }
        Graph => lines!([
            (2, 13),
            (7, 13),
            (10, 4),
            (14, 20),
            (17, 10),
            (19, 13),
            (22, 13)
        ]),
        Chip => {
            for size in [14., 6.] {
                path.push_rect(
                    tiny_skia::Rect::from_xywh(12. - size / 2., 12. - size / 2., size, size)
                        .unwrap(),
                );
            }
            for v in [8, 12, 16] {
                lines!(
                    [(2, v), (5, v)],
                    [(19, v), (22, v)],
                    [(v, 2), (v, 5)],
                    [(v, 19), (v, 22)]
                );
            }
        }
        Link => {
            lines!([(9, 15), (15, 9)]);
            path.move_to(8., 10.);
            path.cubic_to(-4., 19., 5., 28., 14., 16.);
            path.move_to(16., 14.);
            path.cubic_to(28., 5., 19., -4., 10., 8.);
        }
        Route => {
            for (x, y) in [(5., 5.), (19., 19.)] {
                path.push_circle(x, y, 2.6);
            }
            path.move_to(8., 5.);
            path.line_to(17., 5.);
            path.cubic_to(22., 5., 22., 12., 17., 12.);
            path.line_to(7., 12.);
            path.cubic_to(2., 12., 2., 19., 7., 19.);
            path.line_to(16., 19.);
        }
        Film => {
            path.push_rect(tiny_skia::Rect::from_xywh(2., 4., 20., 16.).unwrap());
            lines!(
                [(2, 9), (22, 9)],
                [(7, 4), (10, 9)],
                [(14, 4), (17, 9)],
                [(10, 12), (15, 15), (10, 18), (10, 12)]
            );
        }
        Target => {
            path.push_circle(12., 12., 7.5);
            path.push_circle(12., 12., 2.);
            lines!(
                [(12, 2), (12, 6)],
                [(12, 18), (12, 22)],
                [(2, 12), (6, 12)],
                [(18, 12), (22, 12)]
            );
        }
        Gauge => {
            path.move_to(3., 18.);
            path.cubic_to(-4., -1., 28., -1., 21., 18.);
            lines!(
                [(4, 18), (20, 18)],
                [(12, 15), (17, 9)],
                [(6, 11), (7, 12)],
                [(12, 7), (12, 8)]
            );
            path.push_circle(12., 15., 1.5);
        }
        Layers => lines!(
            [(2, 7), (12, 2), (22, 7), (12, 12), (2, 7)],
            [(2, 12), (12, 17), (22, 12)],
            [(2, 17), (12, 22), (22, 17)]
        ),
        Sun => {
            path.push_circle(12., 12., 4.6);
            lines!(
                [(12, 2), (12, 4)],
                [(12, 20), (12, 22)],
                [(2, 12), (4, 12)],
                [(20, 12), (22, 12)],
                [(5, 5), (6, 6)],
                [(18, 18), (19, 19)],
                [(5, 19), (6, 18)],
                [(18, 6), (19, 5)]
            );
        }
        Cloud | Rain => {
            let y = if kind == Rain { 14. } else { 18. };
            path.move_to(6., y);
            path.cubic_to(1., y, 0., y - 8., 6., y - 8.);
            path.cubic_to(7., y - 14., 17., y - 14., 18., y - 8.);
            path.cubic_to(23., y - 8., 24., y, 18., y);
            path.close();
            if kind == Rain {
                lines!(
                    [(8, 17), (6, 21)],
                    [(13, 17), (11, 21)],
                    [(18, 17), (16, 21)]
                );
            }
        }
        Mist => lines!(
            [(5, 5), (19, 5)],
            [(2, 10), (15, 10)],
            [(19, 10), (22, 10)],
            [(5, 15), (21, 15)],
            [(3, 20), (16, 20)]
        ),
        Folder => lines!(
            [(2, 5), (9, 5), (12, 8), (22, 8), (22, 20), (2, 20), (2, 5)],
            [(2, 11), (22, 11)]
        ),
        Compass => {
            path.push_circle(12., 12., 10.);
            lines!([(17, 7), (14, 14), (7, 17), (10, 10), (17, 7)]);
        }
        Power => lines!([
            (14, 2),
            (5, 14),
            (11, 14),
            (10, 22),
            (20, 9),
            (13, 9),
            (14, 2)
        ]),
        Save => lines!(
            [(3, 3), (17, 3), (21, 7), (21, 21), (3, 21), (3, 3)],
            [(7, 3), (7, 9), (16, 9), (16, 3)],
            [(7, 20), (7, 14), (17, 14), (17, 20)]
        ),
        Undo => {
            lines!([(9, 5), (3, 11), (9, 17)]);
            path.move_to(3., 11.);
            path.line_to(13., 11.);
            path.quad_to(21., 11., 21., 19.);
        }
        Close => lines!([(5, 5), (19, 19)], [(19, 5), (5, 19)]),
        Start => {
            lines!([(6, 3), (21, 12), (6, 21), (6, 3)]);
            filled = true;
        }
        Stop => {
            lines!([(4, 4), (20, 4), (20, 20), (4, 20), (4, 4)]);
            filled = true;
        }
        Alert => lines!(
            [(12, 2), (23, 21), (1, 21), (12, 2)],
            [(12, 9), (12, 14)],
            [(12, 17), (12, 18)]
        ),
        Globe => {
            path.push_circle(12., 12., 10.);
            path.move_to(12., 2.);
            path.cubic_to(5., 8., 5., 16., 12., 22.);
            path.cubic_to(19., 16., 19., 8., 12., 2.);
            lines!([(2, 12), (22, 12)]);
        }
        Check | Info | Clock => {
            path.push_circle(12., 12., 10.);
            match kind {
                Check => lines!([(7, 12), (11, 16), (17, 9)]),
                Clock => lines!([(12, 6), (12, 12), (16, 14)]),
                _ => lines!([(12, 7), (12, 8)], [(12, 11), (12, 17)]),
            }
        }
        Down => lines!([(5, 9), (12, 16), (19, 9)]),
        Right => lines!([(9, 5), (16, 12), (9, 19)]),
        Arrow => lines!([(3, 12), (21, 12)], [(14, 5), (21, 12), (14, 19)]),
    }
    let path = path.finish().unwrap();
    if filled {
        map.fill_path(&path, &paint, FillRule::Winding, t, None);
    } else {
        map.stroke_path(&path, &paint, &stroke, t, None);
    }
    let mut bytes = map.take();
    for rgba in bytes.chunks_exact_mut(4) {
        if rgba[3] > 0 {
            rgba[0] = r;
            rgba[1] = g;
            rgba[2] = b;
        }
    }
    Handle::from_rgba(72, 72, bytes)
}
