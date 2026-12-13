use super::*;

#[test]
fn construct_left_click_without_posting_it() {
    let point = CGPoint::new(73., 41.);
    let [down, up] = click_events(point).unwrap();
    assert_eq!(CGEvent::r#type(Some(&down)), CGEventType::LeftMouseDown);
    assert_eq!(CGEvent::r#type(Some(&up)), CGEventType::LeftMouseUp);
    for event in [down, up] {
        assert_eq!(CGEvent::location(Some(&event)), point);
    }
}
