//! Small original line icons. Render once at high resolution so the same
//! controls have consistent shapes on Windows and Linux without an icon font.
use crate::Msg;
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
