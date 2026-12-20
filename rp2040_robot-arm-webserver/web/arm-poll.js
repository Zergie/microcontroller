// Read-only status polling. Servo power never depends on browser activity.
export async function pollArm(io) {
  if (io.isBusy()) return;
  io.setBusy(true);
  try {
    let data;
    try {
      data = await io.request('/api/arm.json');
    } catch {
      data = await io.request('/api/arm.json');
    }
    io.render(data);
  } catch (error) { io.failed(error); }
  finally { io.setBusy(false); io.flushControl(); }
}
