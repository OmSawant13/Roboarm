define((require, exports, module) => {
  const storeManager = require('State')
  const robotStore   = require('Robot')

  // ─── Robot workspace bounds ────────────────────────────────────────────────
  // The arm reach is ~35 units. We map camera space into this box.
  const WS = {
    x: { min: -18, max: 22 },   // palm left/right → rotate arm
    y: { min: -12, max: 18 },   // palm depth → reach in/out
    z: { min:   3, max: 26 },   // palm height → arm height
  }

  // Smoothing (higher = more lag, less jitter)
  const ALPHA = 0.10

  // Fist threshold: ratio of (sum of tip distances to wrist) / palmSize
  const FIST_THRESH = 0.75

  // MediaPipe landmark indices
  const LM = {
    WRIST:       0,
    INDEX_MCP:   5,
    INDEX_TIP:   8,
    MIDDLE_MCP:  9,
    MIDDLE_TIP: 12,
    RING_TIP:   16,
    PINKY_TIP:  20,
    THUMB_TIP:   4,
  }

  // ─── State store ──────────────────────────────────────────────────────────

  const gestureStore = storeManager.createStore('GestureControl', {
    enabled: false,
    fps: 0,
    handDetected: false,
    gripClosed: false,
    pos: { x: 10, y: 10, z: 10 },
  })

  gestureStore.action('SET_ENABLED', (s, v) => ({ ...s, enabled: v }))
  gestureStore.action('SET_FPS',     (s, v) => ({ ...s, fps: v }))
  gestureStore.action('SET_HAND',    (s, v) => ({ ...s, handDetected: v }))
  gestureStore.action('SET_GRIP',    (s, v) => ({ ...s, gripClosed: v }))
  gestureStore.action('SET_POS',     (s, v) => ({ ...s, pos: v }))

  // Smoothed target position
  let smoothPos = { x: 10, y: 10, z: 10 }
  let frameCount   = 0
  let lastFpsTime  = performance.now()

  // ─── Helpers ──────────────────────────────────────────────────────────────

  const clamp    = (v, lo, hi)           => Math.max(lo, Math.min(hi, v))
  const mapRange = (v, i0, i1, o0, o1)  => o0 + (v - i0) / (i1 - i0) * (o0 === o1 ? 0 : o1 - o0)
  const dist3    = (a, b)               => Math.sqrt((a.x-b.x)**2 + (a.y-b.y)**2 + (a.z-b.z)**2)

  // ─── Fist detection ───────────────────────────────────────────────────────

  function isFist(lm) {
    const w = lm[LM.WRIST]
    const palmSz = dist3(w, lm[LM.INDEX_MCP])
    if (palmSz < 1e-6) return false
    const tips = [LM.THUMB_TIP, LM.INDEX_TIP, LM.MIDDLE_TIP, LM.RING_TIP, LM.PINKY_TIP]
    return tips.reduce((s, i) => s + dist3(w, lm[i]), 0) / palmSz < FIST_THRESH
  }

  // ─── Gripper angle clamp to joint limits ──────────────────────────────────

  const J5_OPEN   =  181 * Math.PI / 180   // rad — near max
  const J5_CLOSE  = -188 * Math.PI / 180   // rad — near min

  // ─── Core: map wrist landmark → smooth IK target position ────────────────

  function updateTarget(lm) {
    const w = lm[LM.WRIST]

    // Camera space: x ∈ [0,1] (left→right), y ∈ [0,1] (top→bottom), z ≈ [-0.2, 0]
    // Note: MediaPipe mirrors horizontally for selfie view — no extra flip needed.

    const rawX = mapRange(clamp(w.x, 0.05, 0.95),  0.05, 0.95, WS.x.max, WS.x.min)
    const rawZ = mapRange(clamp(w.y, 0.05, 0.95),  0.95, 0.05, WS.z.min, WS.z.max)  // inverted
    const rawY = mapRange(clamp(w.z, -0.20, 0.05), -0.20, 0.05, WS.y.max, WS.y.min) // depth

    // EMA smooth
    smoothPos.x += ALPHA * (rawX - smoothPos.x)
    smoothPos.y += ALPHA * (rawY - smoothPos.y)
    smoothPos.z += ALPHA * (rawZ - smoothPos.z)

    gestureStore.dispatch('SET_POS', { ...smoothPos })

    // Dispatch IK target — Robot.js solves all 6 joint angles automatically
    robotStore.dispatch('ROBOT_CHANGE_TARGET', {
      position: {
        x: smoothPos.x,
        y: smoothPos.y,
        z: smoothPos.z,
      },
      rotation: {
        x: Math.PI,   // end-effector pointing downward (standard)
        y: 0,
        z: 0,
      },
    })

    // Gripper: fist = close, open hand = open
    const closed  = isFist(lm)
    const gripAngle = closed ? J5_CLOSE : J5_OPEN

    // Get current angles and just override J5
    const cur = robotStore.getState().angles
    robotStore.dispatch('ROBOT_CHANGE_ANGLES', {
      A0: cur.A0,
      A1: cur.A1,
      A2: cur.A2,
      A3: cur.A3,
      A4: cur.A4,
      A5: gripAngle,
    })

    gestureStore.dispatch('SET_GRIP', closed)
  }

  // ─── MediaPipe results callback ───────────────────────────────────────────

  function onResults(results) {
    const ctx = overlayCanvas.getContext('2d')
    ctx.save()
    ctx.clearRect(0, 0, overlayCanvas.width, overlayCanvas.height)

    // Mirror the canvas for natural selfie view
    ctx.translate(overlayCanvas.width, 0)
    ctx.scale(-1, 1)
    ctx.drawImage(results.image, 0, 0, overlayCanvas.width, overlayCanvas.height)
    ctx.restore()

    if (results.multiHandLandmarks && results.multiHandLandmarks.length > 0) {
      const lm = results.multiHandLandmarks[0]

      // Draw skeleton
      if (typeof drawConnectors !== 'undefined' && typeof HAND_CONNECTIONS !== 'undefined') {
        const mirrorCtx = overlayCanvas.getContext('2d')
        mirrorCtx.save()
        mirrorCtx.translate(overlayCanvas.width, 0)
        mirrorCtx.scale(-1, 1)
        drawConnectors(mirrorCtx, lm, HAND_CONNECTIONS, { color: '#00e5ff', lineWidth: 2 })
        drawLandmarks(mirrorCtx, lm, { color: '#ff4081', lineWidth: 1, radius: 3 })
        mirrorCtx.restore()
      }

      gestureStore.dispatch('SET_HAND', true)

      if (gestureStore.getState().enabled) {
        updateTarget(lm)
      }
    } else {
      gestureStore.dispatch('SET_HAND', false)
    }

    // FPS
    frameCount++
    const now = performance.now()
    if (now - lastFpsTime >= 1000) {
      gestureStore.dispatch('SET_FPS', frameCount)
      frameCount = 0
      lastFpsTime = now
    }

    updateStatusUI()
  }

  // ─── UI ───────────────────────────────────────────────────────────────────

  const style = (el, props) => Object.assign(el.style, props)

  // Camera overlay canvas (bottom-left)
  const overlayCanvas = document.getElementById('gesture-canvas') || document.createElement('canvas')
  overlayCanvas.id     = 'gesture-canvas'
  overlayCanvas.width  = 240
  overlayCanvas.height = 180
  style(overlayCanvas, {
    position: 'fixed', bottom: '16px', left: '16px',
    width: '240px', height: '180px', borderRadius: '12px',
    border: '2px solid #00e5ff', boxShadow: '0 0 20px #00e5ff66',
    zIndex: '9999', background: '#0a0a0a',
  })
  if (!document.getElementById('gesture-canvas')) document.body.appendChild(overlayCanvas)

  // Instruction panel
  const panel = document.getElementById('gesture-panel') || document.createElement('div')
  panel.id = 'gesture-panel'
  style(panel, {
    position: 'fixed', bottom: '202px', left: '16px',
    width: '240px', padding: '10px 14px',
    borderRadius: '12px', background: 'rgba(5,10,20,0.88)',
    color: '#ccc', fontFamily: 'monospace', fontSize: '11px',
    zIndex: '9999', backdropFilter: 'blur(8px)',
    border: '1px solid #00e5ff33', lineHeight: '1.7',
    display: 'none',
  })
  panel.innerHTML = `
    <div style="color:#00e5ff;font-size:12px;margin-bottom:4px;letter-spacing:.1em">HOW TO CONTROL</div>
    <div>👋 <b>Move hand LEFT/RIGHT</b> → base rotates</div>
    <div>☝ <b>Raise/lower hand</b> → arm height</div>
    <div>🤚 <b>Hand toward/away cam</b> → reach in/out</div>
    <div>✊ <b>Make a FIST</b> → gripper closes</div>
    <hr style="border-color:#00e5ff22;margin:6px 0">
    <div style="color:#ffcc00">Press <b>[G]</b> to toggle ON/OFF</div>
  `
  if (!document.getElementById('gesture-panel')) document.body.appendChild(panel)

  // Status bar
  const statusBar = document.getElementById('gesture-status') || document.createElement('div')
  statusBar.id = 'gesture-status'
  style(statusBar, {
    position: 'fixed', bottom: '268px', left: '16px',
    width: '240px', padding: '6px 12px', borderRadius: '20px',
    background: 'rgba(5,10,20,0.88)', color: '#00e5ff',
    fontFamily: 'monospace', fontSize: '11px', zIndex: '9999',
    backdropFilter: 'blur(8px)', border: '1px solid #00e5ff33',
    display: 'flex', alignItems: 'center', gap: '6px',
    letterSpacing: '0.04em',
  })
  if (!document.getElementById('gesture-status')) document.body.appendChild(statusBar)

  // Toggle button
  const toggleBtn = document.getElementById('gesture-toggle') || document.createElement('button')
  toggleBtn.id = 'gesture-toggle'
  style(toggleBtn, {
    position: 'fixed', bottom: '298px', left: '16px',
    width: '240px', padding: '9px 0', borderRadius: '24px',
    background: 'linear-gradient(135deg,#00e5ff18,#00bcd418)',
    color: '#00e5ff', border: '1.5px solid #00e5ff',
    fontFamily: 'monospace', fontSize: '13px', cursor: 'pointer',
    zIndex: '9999', backdropFilter: 'blur(8px)', transition: 'all .2s',
    letterSpacing: '0.05em', fontWeight: 'bold',
  })
  toggleBtn.onmouseenter = () => style(toggleBtn, { background: 'linear-gradient(135deg,#00e5ff44,#00bcd444)', boxShadow: '0 0 16px #00e5ff55' })
  toggleBtn.onmouseleave = () => style(toggleBtn, { background: 'linear-gradient(135deg,#00e5ff18,#00bcd418)', boxShadow: 'none' })
  if (!document.getElementById('gesture-toggle')) document.body.appendChild(toggleBtn)

  // Info toggle button
  const infoBtn = document.getElementById('gesture-info') || document.createElement('button')
  infoBtn.id        = 'gesture-info'
  infoBtn.innerHTML = '❓'
  style(infoBtn, {
    position: 'fixed', bottom: '298px', left: '268px',
    width: '36px', height: '36px', borderRadius: '50%',
    background: 'rgba(5,10,20,0.88)', color: '#00e5ff',
    border: '1.5px solid #00e5ff44', fontFamily: 'monospace',
    fontSize: '14px', cursor: 'pointer', zIndex: '9999',
  })
  infoBtn.onclick = () => {
    panel.style.display = panel.style.display === 'none' ? 'block' : 'none'
  }
  if (!document.getElementById('gesture-info')) document.body.appendChild(infoBtn)

  // ─── Update UI ────────────────────────────────────────────────────────────

  function updateStatusUI() {
    const s = gestureStore.getState()
    const on = s.enabled

    if (on) {
      if (s.handDetected) {
        const pos = s.pos
        const grip = s.gripClosed ? '✊ CLOSED' : '🖐 OPEN'
        statusBar.innerHTML =
          `<span style="color:#00ff88">●</span> x:${pos.x.toFixed(1)} y:${pos.y.toFixed(1)} z:${pos.z.toFixed(1)} | ${grip}`
        statusBar.style.color = '#00ff88'
      } else {
        statusBar.innerHTML = `<span style="color:#ffcc00">●</span> No hand — show hand to camera`
        statusBar.style.color = '#ffcc00'
      }
    } else {
      statusBar.innerHTML = `<span style="color:#444">●</span> Gesture OFF — press [G] or click button`
      statusBar.style.color = '#888'
    }

    toggleBtn.textContent = on ? '⏸ Disable Gesture [G]' : '✋ Enable Gesture [G]'
    style(toggleBtn, {
      color: on ? '#00ff88' : '#00e5ff',
      borderColor: on ? '#00ff88' : '#00e5ff',
    })
  }

  // ─── Toggle logic ─────────────────────────────────────────────────────────

  function toggle() {
    const cur = gestureStore.getState().enabled
    gestureStore.dispatch('SET_ENABLED', !cur)
    updateStatusUI()
  }

  toggleBtn.addEventListener('click', toggle)

  // Keyboard shortcut [G]
  window.addEventListener('keydown', (e) => {
    if (e.key === 'g' || e.key === 'G') toggle()
  })

  // ─── MediaPipe init ───────────────────────────────────────────────────────

  const videoEl = document.getElementById('gesture-video') || document.createElement('video')
  videoEl.id = 'gesture-video'
  videoEl.setAttribute('autoplay', '')
  videoEl.setAttribute('playsinline', '')
  videoEl.setAttribute('muted', '')
  style(videoEl, { position: 'fixed', opacity: '0', pointerEvents: 'none', top: '-9999px', width: '1px', height: '1px' })
  if (!document.getElementById('gesture-video')) document.body.appendChild(videoEl)

  function initMediaPipe() {
    if (typeof Hands === 'undefined') {
      setTimeout(initMediaPipe, 300)
      return
    }

    const hands = new Hands({
      locateFile: (file) => `https://cdn.jsdelivr.net/npm/@mediapipe/hands/${file}`,
    })
    hands.setOptions({
      maxNumHands:            1,
      modelComplexity:        1,
      minDetectionConfidence: 0.60,
      minTrackingConfidence:  0.50,
    })
    hands.onResults(onResults)

    const startCamera = (stream) => {
      videoEl.srcObject = stream
      videoEl.play()
      const loop = async () => {
        if (videoEl.readyState >= 2) await hands.send({ image: videoEl })
        requestAnimationFrame(loop)
      }
      loop()
      statusBar.innerHTML = '<span style="color:#888">●</span> Camera ready — show your hand'
      console.log('[GestureControl] ✅ Camera started')
    }

    if (typeof Camera !== 'undefined') {
      const cam = new Camera(videoEl, {
        onFrame: async () => { await hands.send({ image: videoEl }) },
        width: 640, height: 480,
      })
      cam.start().catch((err) => {
        console.error('[GestureControl] Camera error', err)
        statusBar.textContent = '❌ Camera error: ' + err.message
      })
    } else {
      navigator.mediaDevices
        .getUserMedia({ video: { width: 640, height: 480, facingMode: 'user' } })
        .then(startCamera)
        .catch((err) => {
          console.error('[GestureControl] getUserMedia error', err)
          statusBar.textContent = '❌ Camera denied — ' + err.message
        })
    }
  }

  initMediaPipe()
  updateStatusUI()

  module.exports = gestureStore
})
