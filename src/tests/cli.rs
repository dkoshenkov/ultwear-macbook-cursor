use super::*;
use clap::CommandFactory;

#[test]
fn modes_and_limits() {
    Cli::command().debug_assert();
    let parse = |s: &str| {
        Cli::try_parse_from(std::iter::once("ult-probe").chain(s.split_whitespace()))
            .map(|cli| cli.mode)
    };
    assert_eq!(parse("").unwrap(), None);
    for (command, mode) in [
        ("--gyro 1", Mode::Gyro { seconds: 1 }),
        ("--listen 300", Mode::Listen { seconds: 300 }),
        ("--tap-test 30", Mode::TapTest { seconds: 30 }),
        (
            "--pointer",
            Mode::Pointer {
                seconds: 0,
                angles: vec![],
                tap: false,
                live: false,
                report: None,
            },
        ),
        (
            "--pointer --tap",
            Mode::Pointer {
                seconds: 0,
                angles: vec![],
                tap: true,
                live: false,
                report: None,
            },
        ),
        (
            "--pointer 60 --tap",
            Mode::Pointer {
                seconds: 60,
                angles: vec![],
                tap: true,
                live: false,
                report: None,
            },
        ),
        (
            "--pointer 0 24 16",
            Mode::Pointer {
                seconds: 0,
                angles: vec![24., 16.],
                tap: false,
                live: false,
                report: None,
            },
        ),
    ] {
        assert_eq!(parse(command).unwrap(), Some(mode));
    }
    assert_eq!(
        parse("--pointer 60 24 16 --tap --report motion.html").unwrap(),
        Some(Mode::Pointer {
            seconds: 60,
            angles: vec![24., 16.],
            tap: true,
            live: false,
            report: Some("motion.html".into())
        })
    );
    for args in [
        "--pointer --live",
        "pointer 0 --live --tap --report motion.html",
    ] {
        assert!(matches!(
            parse(args).unwrap(),
            Some(Mode::Pointer { live: true, .. })
        ));
    }
    for args in [
        "--live",
        "--gyro 10 --live",
        "--pointer --live --live",
        "--report other.html",
        "--gyro 10 --report other.html",
        "--pointer --report",
        "--tap",
        "--tap-test 30 --tap",
        "--gyro 0",
        "--listen 301",
        "--gyro 10 --pointer",
        "--pointer 2",
        "--pointer -1",
        "--pointer 3 12",
        "--pointer 60 NaN 12",
        "--pointer 60 1 4",
        "--pointer 60 80 81",
        "--pointer --tap-test",
        "--pointer --tap --tap",
        "--pointer 3 4 5 6",
    ] {
        assert!(parse(args).is_err(), "{args}");
    }
}
