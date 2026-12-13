"""WebRTC recording page adapted from vision_light/main.py."""
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import shutil
import threading

WEB_HTTP_PORT = 8000
WEB_SIGNALING_PORT = 8001
STUN_SERVER = "stun:stun.miwifi.com:3478"
STREAM_BITRATE = 800_000
LOCAL_RECORD_DIR = "/root/maixcam2_recordings"
LOCAL_RECORD_FREE_MARGIN = 100 * 1024 * 1024
RECORDING_WRITE_LOCK = threading.Lock()

WEB_PAGE = """\
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Video Saver</title>
    <style>
        :root {
            --color-obsidian: #08080a;
            --color-onyx: #121317;
            --color-bone: #e2e3e9;
            --color-copper: #cc9166;
            --color-copper-hover: #e0a378;
        }
        html, body {
            margin: 0;
            min-height: 100vh;
            background: var(--color-obsidian);
            color: var(--color-bone);
            font-family: 'Noto Sans SC', sans-serif;
            overflow-x: hidden;
        }
        .glow-ball {
            position: fixed;
            top: 0; left: 0;
            width: 800px; height: 800px;
            background: radial-gradient(circle, rgba(204,145,102,0.15) 0%, rgba(204,145,102,0) 60%);
            border-radius: 50%;
            transform: translate(calc(var(--mouse-x, 0px) - 400px), calc(var(--mouse-y, 0px) - 400px));
            pointer-events: none;
            z-index: 0;
            transition: transform 0.1s ease-out;
        }
        body {
            display: flex;
            justify-content: center;
            align-items: center;
            box-sizing: border-box;
            padding: 24px;
        }
        #container {
            width: 100%;
            max-width: 1350px;
            text-align: center;
            position: relative;
            z-index: 10;
            background: rgba(255, 255, 255, 0.02);
            backdrop-filter: blur(20px);
            -webkit-backdrop-filter: blur(20px);
            border: 1px solid rgba(255, 255, 255, 0.05);
            border-radius: 24px;
            padding: 40px;
            box-shadow: 0 24px 60px rgba(0,0,0,0.4), inset 0 0 20px rgba(255,255,255,0.02);
            animation: fadeIn 0.8s ease-out;
        }
        @keyframes fadeIn {
            from { opacity: 0; transform: translateY(20px); }
            to { opacity: 1; transform: translateY(0); }
        }
        #title {
            margin-bottom: 30px;
            font-family: 'Playfair Display', 'Noto Sans SC', serif;
            font-size: clamp(28px, 4vw, 42px);
            font-weight: 500;
            color: var(--color-bone);
            letter-spacing: 1px;
        }
        #video-wrap {
            position: relative;
            overflow: hidden;
            width: 100%;
            border-radius: 16px;
            background: var(--color-onyx);
            box-shadow: 0 18px 45px rgba(0, 0, 0, 0.5);
            border: 1px solid rgba(255, 255, 255, 0.08);
        }
        #video {
            display: block;
            width: 100%;
            max-height: 72vh;
            background: var(--color-onyx);
            object-fit: contain;
        }
        .badge {
            position: absolute;
            bottom: 20px;
            padding: 8px 16px;
            border-radius: 12px;
            background: rgba(0, 0, 0, 0.6);
            font-size: 14px;
            backdrop-filter: blur(10px);
            border: 1px solid rgba(255, 255, 255, 0.1);
            color: var(--color-bone);
        }
        #resolution-badge { left: 20px; }
        #status { right: 20px; }

        #record-controls {
            display: flex;
            flex-wrap: wrap;
            justify-content: center;
            align-items: center;
            gap: 16px;
            margin-bottom: 30px;
        }
        select, button {
            height: 44px;
            border: 1px solid rgba(255, 255, 255, 0.15);
            border-radius: 12px;
            color: var(--color-bone);
            font-size: 15px;
            font-family: inherit;
            outline: none;
            background: rgba(255, 255, 255, 0.05);
            transition: all 0.3s ease;
        }
        select {
            padding: 0 16px;
            cursor: pointer;
            appearance: none;
        }
        select:hover {
            border-color: rgba(255, 255, 255, 0.3);
        }
        select option {
            background: var(--color-obsidian);
            color: var(--color-bone);
        }
        button {
            min-width: 140px;
            padding: 0 24px;
            background: var(--color-copper);
            color: #fff;
            border: none;
            cursor: pointer;
            font-weight: 500;
            box-shadow: 0 4px 15px rgba(204, 145, 102, 0.3);
        }
        button:hover:not(:disabled) {
            background: var(--color-copper-hover);
            transform: translateY(-2px);
            box-shadow: 0 6px 20px rgba(204, 145, 102, 0.4);
        }
        button.recording {
            background: #e06b6b;
            box-shadow: 0 0 0 4px rgba(224, 107, 107, 0.2);
            animation: pulse 2s infinite;
        }
        @keyframes pulse {
            0% { box-shadow: 0 0 0 0 rgba(224, 107, 107, 0.4); }
            70% { box-shadow: 0 0 0 10px rgba(224, 107, 107, 0); }
            100% { box-shadow: 0 0 0 0 rgba(224, 107, 107, 0); }
        }
        button:disabled, select:disabled {
            cursor: not-allowed;
            opacity: 0.5;
            transform: none;
            box-shadow: none;
        }
        #record-timer {
            font-family: 'Playfair Display', monospace;
            font-size: 22px;
            min-width: 70px;
            color: var(--color-copper);
        }
        #record-message {
            flex-basis: 100%;
            color: #aaa;
            font-size: 14px;
            margin-top: 8px;
        }
        #fullscreen-btn {
            position: fixed;
            right: 30px;
            bottom: 30px;
            display: none;
            width: 56px;
            height: 56px;
            border: 1px solid rgba(255, 255, 255, 0.1);
            border-radius: 50%;
            background: rgba(255, 255, 255, 0.05);
            color: #fff;
            font-size: 24px;
            cursor: pointer;
            backdrop-filter: blur(10px);
            z-index: 100;
            transition: all 0.3s ease;
        }
        #fullscreen-btn:hover {
            background: rgba(255, 255, 255, 0.15);
            transform: scale(1.1);
        }
        #playback-section {
            margin-top: 24px;
            text-align: left;
            display: none;
        }
        #playback-section h3 {
            margin: 0 0 12px 0;
            font-size: 16px;
            font-weight: 500;
            color: var(--color-copper);
        }
        #playback-list {
            display: flex;
            flex-wrap: wrap;
            gap: 10px;
            margin-bottom: 14px;
        }
        .clip-btn {
            min-width: auto;
            height: 36px;
            padding: 0 14px;
            font-size: 13px;
            background: rgba(255, 255, 255, 0.08);
            border: 1px solid rgba(255, 255, 255, 0.16);
            box-shadow: none;
        }
        .clip-btn.active {
            background: var(--color-copper);
            border-color: var(--color-copper);
        }
        #playback-video {
            width: 100%;
            max-height: 50vh;
            border-radius: 12px;
            background: var(--color-onyx);
            border: 1px solid rgba(255, 255, 255, 0.08);
        }
        @media (max-width: 600px) {
            #container { padding: 20px; }
            #title { font-size: 24px; }
            button, select { height: 40px; font-size: 14px; }
        }
    </style>
</head>
<body>
    <div class="glow-ball"></div>
    <main id="container">
        <div id="title">Video Saver</div>
        <div id="record-controls">
            <label for="record-target" style="display:none;">保存位置</label>
            <select id="record-target">
                <option value="computer">💻 保存至电脑端</option>
                <option value="maixcam">📷 保存至 MaixCam2</option>
            </select>
            <button id="record-button" disabled>● 开始录制</button>
            <span id="record-timer">00:00</span>
            <div id="record-message">连接视频后即可录制</div>
        </div>
        <div id="video-wrap">
            <video id="video" autoplay playsinline muted></video>
            <div id="resolution-badge" class="badge">
                <span id="resolution">-- × --</span>
                <span style="margin-left: 8px; opacity: 0.85;">H264</span>
            </div>
            <div id="status" class="badge">正在连接</div>
        </div>
        <section id="playback-section">
            <h3>本次录制回放（同时已下载至电脑）</h3>
            <div id="playback-list"></div>
            <video id="playback-video" controls playsinline></video>
        </section>
    </main>
    <button id="fullscreen-btn" title="全屏">⛶</button>
    <script>
        document.addEventListener('mousemove', (e) => {
            document.body.style.setProperty('--mouse-x', e.clientX + 'px');
            document.body.style.setProperty('--mouse-y', e.clientY + 'px');
        });

        const signalingPort = __SIGNALING_PORT__;
        const stunServer = "__STUN_SERVER__";
        const clientId = Math.random().toString(36).slice(2, 12);
        const socketUrl = `ws://${window.location.hostname}:${signalingPort}/${clientId}`;
        const socket = new WebSocket(socketUrl);
        const video = document.getElementById("video");
        const statusBox = document.getElementById("status");
        const resolutionBox = document.getElementById("resolution");
        const fullscreenButton = document.getElementById("fullscreen-btn");
        const recordTarget = document.getElementById("record-target");
        const recordButton = document.getElementById("record-button");
        const recordTimer = document.getElementById("record-timer");
        const recordMessage = document.getElementById("record-message");
        const playbackSection = document.getElementById("playback-section");
        const playbackList = document.getElementById("playback-list");
        const playbackVideo = document.getElementById("playback-video");
        const recordingBitrate = __RECORD_BITRATE__;
        let clipIndex = 0;
        let peer = null;
        let mediaRecorder = null;
        let recordedChunks = [];
        let recordingDestination = "computer";
        let recordingStartedAt = 0;
        let recordingTimerId = null;

        function setStatus(text) {
            statusBox.textContent = text;
        }

        function updateResolution() {
            if (video.videoWidth && video.videoHeight) {
                resolutionBox.textContent = `${video.videoWidth} × ${video.videoHeight}`;
            }
        }

        function timestampName() {
            const now = new Date();
            const pad = (value) => String(value).padStart(2, "0");
            return `${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}_` +
                   `${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
        }

        function elapsedText(milliseconds) {
            const seconds = Math.floor(milliseconds / 1000);
            const hours = Math.floor(seconds / 3600);
            const minutes = Math.floor((seconds % 3600) / 60);
            const remainSeconds = seconds % 60;
            const pad = (value) => String(value).padStart(2, "0");
            if (hours > 0) {
                return `${pad(hours)}:${pad(minutes)}:${pad(remainSeconds)}`;
            }
            return `${pad(minutes)}:${pad(remainSeconds)}`;
        }

        function recorderExtension(mimeType) {
            return mimeType && mimeType.toLowerCase().includes("mp4") ? "mp4" : "webm";
        }

        function createRecorder(stream) {
            const candidates = [
                "video/mp4;codecs=avc1.42E01E",
                "video/webm;codecs=vp9",
                "video/webm;codecs=vp8",
                "video/webm"
            ];

            for (const mimeType of candidates) {
                if (MediaRecorder.isTypeSupported &&
                    !MediaRecorder.isTypeSupported(mimeType)) {
                    continue;
                }
                try {
                    return new MediaRecorder(stream, {
                        mimeType,
                        videoBitsPerSecond: recordingBitrate
                    });
                } catch (error) {
                    console.warn(`Recorder format unavailable: ${mimeType}`, error);
                }
            }

            return new MediaRecorder(stream, {
                videoBitsPerSecond: recordingBitrate
            });
        }

        function addPlaybackClip(blob, filename) {
            const clipUrl = URL.createObjectURL(blob);
            clipIndex += 1;
            playbackSection.style.display = "block";
            const btn = document.createElement("button");
            btn.type = "button";
            btn.className = "clip-btn";
            btn.textContent = `#${clipIndex} ${filename}`;
            btn.onclick = () => {
                playbackList.querySelectorAll(".clip-btn").forEach((el) => el.classList.remove("active"));
                btn.classList.add("active");
                playbackVideo.src = clipUrl;
                playbackVideo.play().catch(() => {});
            };
            playbackList.prepend(btn);
            btn.click();
        }

        function downloadRecording(blob, filename) {
            const url = URL.createObjectURL(blob);
            const link = document.createElement("a");
            link.href = url;
            link.download = filename;
            document.body.appendChild(link);
            link.click();
            link.remove();
            setTimeout(() => URL.revokeObjectURL(url), 30000);
        }

        async function uploadRecording(blob, extension, timestamp) {
            const response = await fetch("/api/recordings", {
                method: "POST",
                headers: {
                    "Content-Type": blob.type || `video/${extension}`,
                    "X-Recording-Extension": extension,
                    "X-Recording-Timestamp": timestamp
                },
                body: blob
            });
            let result = {};
            try {
                result = await response.json();
            } catch (error) {
                result = {};
            }
            if (!response.ok || !result.ok) {
                throw new Error(result.error || `HTTP ${response.status}`);
            }
            return result;
        }

        function restoreRecordControls() {
            const hasLiveVideo = video.srcObject &&
                video.srcObject.getVideoTracks().some((track) => track.readyState === "live");
            recordButton.disabled =
                !hasLiveVideo || !("MediaRecorder" in window) || mediaRecorder !== null;
            recordButton.classList.remove("recording");
            recordButton.textContent = "● 开始录制";
            recordTarget.disabled = false;
        }

        async function finishRecording() {
            clearInterval(recordingTimerId);
            recordingTimerId = null;
            recordButton.disabled = true;
            recordButton.classList.remove("recording");
            recordButton.textContent = "保存中...";

            const mimeType = mediaRecorder.mimeType ||
                (recordedChunks[0] && recordedChunks[0].type) ||
                "video/webm";
            const extension = recorderExtension(mimeType);
            const timestamp = timestampName();
            const filename = `${timestamp}.${extension}`;
            const blob = new Blob(recordedChunks, { type: mimeType });
            recordedChunks = [];

            if (!blob.size) {
                recordMessage.textContent = "录制失败：没有产生视频数据";
                mediaRecorder = null;
                restoreRecordControls();
                return;
            }

            try {
                addPlaybackClip(blob, filename);
                if (recordingDestination === "maixcam") {
                    const result = await uploadRecording(blob, extension, timestamp);
                    recordMessage.textContent = `已保存到 MaixCam2：${result.path}`;
                } else {
                    downloadRecording(blob, filename);
                    recordMessage.textContent = `已保存到电脑：${filename}`;
                }
            } catch (error) {
                console.error(error);
                if (recordingDestination === "maixcam") {
                    downloadRecording(blob, filename);
                    recordMessage.textContent =
                        `MaixCam2 保存失败，已转为电脑下载：${error.message}`;
                } else {
                    recordMessage.textContent = `电脑保存失败：${error.message}`;
                }
            } finally {
                mediaRecorder = null;
                restoreRecordControls();
            }
        }

        function startRecording() {
            if (!video.srcObject || !("MediaRecorder" in window)) {
                recordMessage.textContent = "当前浏览器不支持录制或视频尚未连接";
                return;
            }

            try {
                mediaRecorder = createRecorder(video.srcObject);
                recordedChunks = [];
                recordingDestination = recordTarget.value;
                mediaRecorder.ondataavailable = (event) => {
                    if (event.data && event.data.size > 0) {
                        recordedChunks.push(event.data);
                    }
                };
                mediaRecorder.onerror = (event) => {
                    console.error(event.error);
                    recordMessage.textContent = `录制错误：${event.error.message}`;
                };
                mediaRecorder.onstop = finishRecording;
                mediaRecorder.start(1000);

                recordingStartedAt = performance.now();
                recordTimer.textContent = "00:00";
                recordingTimerId = setInterval(() => {
                    recordTimer.textContent =
                        elapsedText(performance.now() - recordingStartedAt);
                }, 500);
                recordTarget.disabled = true;
                recordButton.classList.add("recording");
                recordButton.textContent = "■ 停止录制";
                recordMessage.textContent = recordingDestination === "maixcam"
                    ? "正在录制，停止后保存到 MaixCam2"
                    : "正在录制，停止后下载到电脑";
            } catch (error) {
                console.error(error);
                mediaRecorder = null;
                recordMessage.textContent = `无法开始录制：${error.message}`;
                restoreRecordControls();
            }
        }

        function stopRecording() {
            if (mediaRecorder && mediaRecorder.state === "recording") {
                recordButton.disabled = true;
                recordButton.textContent = "正在停止...";
                mediaRecorder.stop();
            }
        }

        function waitForIceGathering(connection) {
            if (connection.iceGatheringState === "complete") {
                return Promise.resolve();
            }

            return new Promise((resolve) => {
                const checkState = () => {
                    if (connection.iceGatheringState === "complete") {
                        connection.removeEventListener("icegatheringstatechange", checkState);
                        resolve();
                    }
                };
                connection.addEventListener("icegatheringstatechange", checkState);
                setTimeout(() => {
                    connection.removeEventListener("icegatheringstatechange", checkState);
                    resolve();
                }, 600);
            });
        }

        async function handleOffer(message) {
            if (peer) {
                stopRecording();
                peer.close();
            }

            // Pure offline LAN hotspot mode: empty iceServers avoids 3 s external STUN hang.
            peer = new RTCPeerConnection({
                bundlePolicy: "max-bundle",
                iceServers: []
            });

            peer.ontrack = (event) => {
                video.srcObject = event.streams[0];
                video.play();
                fullscreenButton.style.display = "block";
                restoreRecordControls();
                if (!mediaRecorder) {
                    recordMessage.textContent = "可选择保存位置并开始录制";
                }
                setStatus("已连接");
            };
            peer.onconnectionstatechange = () => {
                if (peer.connectionState === "failed" ||
                    peer.connectionState === "disconnected" ||
                    peer.connectionState === "closed") {
                    stopRecording();
                    recordButton.disabled = true;
                    setStatus("连接断开");
                }
            };

            await peer.setRemoteDescription({
                type: message.type,
                sdp: message.sdp
            });
            await peer.setLocalDescription(await peer.createAnswer());
            await waitForIceGathering(peer);

            socket.send(JSON.stringify({
                id: "server",
                type: peer.localDescription.type,
                sdp: peer.localDescription.sdp
            }));
        }

        socket.onopen = () => {
            setStatus("正在获取视频");
            socket.send(JSON.stringify({ id: "server", type: "request" }));
        };
        socket.onmessage = async (event) => {
            if (typeof event.data !== "string") {
                return;
            }
            const message = JSON.parse(event.data);
            if (message.type === "offer") {
                try {
                    await handleOffer(message);
                } catch (error) {
                    console.error(error);
                    setStatus("连接失败");
                }
            }
        };
        socket.onerror = () => setStatus("信令连接失败");
        socket.onclose = () => {
            if (!peer || peer.connectionState !== "connected") {
                setStatus("信令已断开");
            }
        };

        video.addEventListener("loadedmetadata", updateResolution);
        video.addEventListener("resize", updateResolution);
        recordButton.onclick = () => {
            if (mediaRecorder && mediaRecorder.state === "recording") {
                stopRecording();
            } else if (!mediaRecorder) {
                startRecording();
            }
        };
        window.addEventListener("beforeunload", (event) => {
            if (mediaRecorder && mediaRecorder.state === "recording") {
                event.preventDefault();
                event.returnValue = "";
            }
        });
        fullscreenButton.onclick = () => {
            if (!document.fullscreenElement) {
                video.requestFullscreen?.();
            } else {
                document.exitFullscreen?.();
            }
        };
    </script>
</body>
</html>
"""

# 预编译网页字节，替换占位符
WEB_PAGE_BYTES = (
    WEB_PAGE.replace("__SIGNALING_PORT__", str(WEB_SIGNALING_PORT))
    .replace("__STUN_SERVER__", STUN_SERVER)
    .replace("__RECORD_BITRATE__", str(STREAM_BITRATE))
    .encode("utf-8")
)


# ============================================================
# HTTP 服务器 (网页 + 录像上传 API)
# ============================================================
class WebPageHandler(BaseHTTPRequestHandler):
    """处理网页请求和录像上传"""

    def send_json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(WEB_PAGE_BYTES)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(WEB_PAGE_BYTES)
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self.send_error(404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path != "/api/recordings":
            self.send_json(404, {"ok": False, "error": "接口不存在"})
            return

        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            content_length = 0
        if content_length <= 0:
            self.send_json(400, {"ok": False, "error": "录像数据为空"})
            return

        extension = self.headers.get("X-Recording-Extension", "webm").lower()
        if extension not in ("mp4", "webm"):
            self.send_json(400, {"ok": False, "error": "不支持的录像格式"})
            return

        temporary_path = None
        try:
            os.makedirs(LOCAL_RECORD_DIR, exist_ok=True)
            free_bytes = shutil.disk_usage(LOCAL_RECORD_DIR).free
            if content_length + LOCAL_RECORD_FREE_MARGIN > free_bytes:
                self.send_json(
                    507,
                    {
                        "ok": False,
                        "error": "MaixCam2 存储空间不足，请清理录像后重试",
                    },
                )
                return

            with RECORDING_WRITE_LOCK:
                requested_timestamp = self.headers.get(
                    "X-Recording-Timestamp",
                    "",
                )
                timestamp_is_valid = (
                    len(requested_timestamp) == 15
                    and requested_timestamp[8] == "_"
                    and requested_timestamp[:8].isdigit()
                    and requested_timestamp[9:].isdigit()
                )
                timestamp = (
                    requested_timestamp
                    if timestamp_is_valid
                    else datetime.now().strftime("%Y%m%d_%H%M%S")
                )
                filename = f"{timestamp}.{extension}"
                final_path = os.path.join(LOCAL_RECORD_DIR, filename)
                sequence = 1
                while os.path.exists(final_path):
                    filename = f"{timestamp}_{sequence:02d}.{extension}"
                    final_path = os.path.join(LOCAL_RECORD_DIR, filename)
                    sequence += 1

                temporary_path = f"{final_path}.part"
                remaining = content_length
                with open(temporary_path, "wb") as recording_file:
                    while remaining:
                        chunk = self.rfile.read(min(1024 * 1024, remaining))
                        if not chunk:
                            raise ConnectionError("录像上传中断")
                        recording_file.write(chunk)
                        remaining -= len(chunk)
                    recording_file.flush()
                    os.fsync(recording_file.fileno())

                os.replace(temporary_path, final_path)
                temporary_path = None

            print(f"Recording saved: {final_path} ({content_length} bytes)")
            self.send_json(
                200,
                {
                    "ok": True,
                    "filename": filename,
                    "path": final_path,
                    "size": content_length,
                },
            )
        except Exception as exc:
            if temporary_path and os.path.exists(temporary_path):
                try:
                    os.remove(temporary_path)
                except OSError:
                    pass
            print(f"Failed to save recording: {exc}")
            self.send_json(500, {"ok": False, "error": str(exc)})

    def log_message(self, format, *args):
        # 静默 HTTP 日志，避免刷屏
        return


class WebPageServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def start_web_page_server():
    """启动网页 HTTP 服务器 (守护线程)"""
    server = WebPageServer(("", WEB_HTTP_PORT), WebPageHandler)
    thread = threading.Thread(
        target=server.serve_forever,
        name="maixcam2-web-page",
        daemon=True,
    )
    try:
        thread.start()
    except Exception:
        server.server_close()
        raise
    return server, thread


def stop_web_page_server(server, thread):
    """安全停止网页服务器"""
    if server is None:
        return
    try:
        server.shutdown()
        server.server_close()
        if thread is not None:
            thread.join(timeout=2)
    except Exception as exc:
        print(f"Warning: failed to stop web page server: {exc}")


