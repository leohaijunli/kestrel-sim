//! In-process C ABI for the existing JSBSim Python host, one session per thread.
use kestrel_sim::wing_hil::Wing;
use std::cell::RefCell;
thread_local! { static SESSION:RefCell<Option<Wing>> = const { RefCell::new(None) }; }

#[no_mangle]
pub extern "C" fn ks_open() -> i32 {
    SESSION.with(|cell| {
        if cell.borrow().is_some() {
            return -1;
        }
        match Wing::bind() {
            Ok(w) => {
                cell.replace(Some(w));
                0
            }
            Err(e) => {
                eprintln!("{e}");
                -1
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn ks_close() {
    SESSION.with(|s| {
        s.take();
    });
}

/// # Safety
/// Input must be 26 initialized doubles and output 18 writable doubles.
/// Both must remain valid for the call on the session's opening thread.
#[no_mangle]
pub unsafe extern "C" fn ks_exchange(
    input: *const [f64; 26],
    pace: f64,
    out: *mut [f64; 18],
) -> i32 {
    if input.is_null() || out.is_null() {
        return -1;
    }
    SESSION.with(|s| {
        let mut session = s.borrow_mut();
        let Some(wing) = session.as_mut() else {
            return -1;
        };
        match wing.exchange(unsafe { &*input }, pace) {
            Ok(frame) => {
                unsafe { out.write(frame) };
                0
            }
            Err(e) => {
                eprintln!("Rust HIL: {e}");
                -1
            }
        }
    })
}
