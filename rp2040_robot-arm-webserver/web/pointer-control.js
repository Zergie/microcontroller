// Each control owns one pointer independently; another finger cannot take it over.
export function bindPointerDrag(element, update, end = () => {}) {
  let pointer;
  function cancel() {
    const previous = pointer;
    pointer = undefined;
    if (previous !== undefined && element.hasPointerCapture(previous)) element.releasePointerCapture(previous);
    if (previous !== undefined) end();
  }
  element.onpointerdown = event => {
    if (element.disabled || pointer !== undefined || (event.pointerType === 'mouse' && event.button !== 0)) return;
    event.preventDefault();
    pointer = event.pointerId;
    element.focus({preventScroll:true});
    element.setPointerCapture(pointer);
    update(event);
  };
  element.onpointermove = event => {
    if (event.pointerId !== pointer) return;
    if (element.disabled) { cancel(); return; }
    event.preventDefault(); update(event);
  };
  element.onpointerup = event => {
    if (event.pointerId !== pointer) return;
    if (!element.disabled) update(event);
    cancel();
  };
  element.onpointercancel = element.onlostpointercapture = event => {
    if (event.pointerId === pointer) cancel();
  };
  return {get active(){return pointer !== undefined;},cancel};
}

export function bindRangePointer(input, vertical = false) {
  return bindPointerDrag(input, event => {
    const rect = input.getBoundingClientRect();
    const length = vertical ? rect.height : rect.width;
    if (length <= 28) return;
    // Match the 28 px thumb: its center travels between the two end caps.
    const coordinate = vertical ? rect.bottom-event.clientY : event.clientX-rect.left;
    const ratio = Math.max(0,Math.min(1,(coordinate-14)/(length-28)));
    const min = Number(input.min), max = Number(input.max), step = Number(input.step) || 1;
    const value = Math.max(min,Math.min(max,min+Math.round(ratio*(max-min)/step)*step));
    if (Number(input.value) === value) return;
    input.value = value;
    input.dispatchEvent(new Event('input',{bubbles:true}));
  });
}
