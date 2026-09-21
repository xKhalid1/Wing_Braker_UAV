"""LLM interception approver - runs as a separate node.

Subscribes to mission_state + detections + vehicle_status; when the brain
enters DECISION it evaluates the pending interception and answers via the
/request_interception service with approver="llm:<provider>:<model>".

Providers (stdlib only — no new pip dependencies):
    mock      - deterministic policy: approve iff confidence >= threshold.
                No network, no API key. Default / safe fallback.
    ollama    - local Ollama server (default http://localhost:11434).
                No API key. Good on-device option for the field laptop.
    openai    - ANY OpenAI-compatible Chat Completions endpoint via urllib.
                Default https://api.openai.com/v1 (needs OPENAI_API_KEY);
                set openai_base_url + api_key_env for DeepSeek, Alibaba Qwen,
                Zhipu GLM, Moonshot Kimi, OpenRouter, Groq, Together, Mistral,
                vLLM, LM Studio, or Ollama's /v1 API — no code changes.
    anthropic - Anthropic Messages API via urllib (needs ANTHROPIC_API_KEY).

Any provider error (no key, no server, timeout, unparseable answer) falls
back to the mock policy when `fallback_to_mock` is true (default), so the
mission never deadlocks waiting for an LLM. The fallback + reason are
logged and sent as the approver string suffix.

Run only when brain's approval_mode is "llm":
    ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true
"""

import json
import os
import time
import urllib.request

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from wingbreaker_interfaces.msg import (
    IntruderDetection,
    MissionState,
    VehicleStatus,
)
from wingbreaker_interfaces.srv import RequestInterception

DECISION_PROMPT = """You are the interception authority for an autonomous \
fixed-wing UAV defending a runway. Decide APPROVE or DENY for firing a \
simulated interceptor at the detected intruder drone.

Rules of engagement:
- APPROVE only if confidence >= {conf_threshold:.2f} AND the intruder is \
airborne-relevant (altitude above 5 m) AND ownship battery >= 25%.
- DENY if confidence is below threshold, or battery is low, or the vehicle \
is not safely airborne.
- When in doubt, DENY (a denied lock resumes patrol; nothing is lost).

Current situation:
- detection confidence: {confidence:.2f} (threat {threat})
- intruder position: lat {lat:.6f}, lon {lon:.6f}, alt {alt:.1f} m
- laser range: {range_m} m (laser locked: {laser})
- ownship: connected={connected}, airborne={airborne}, \
battery={battery:.0f}%, alt={own_alt:.1f} m, heading={heading:.0f} deg

Reply with exactly one word: APPROVE or DENY, then a one-line reason."""


def _parse_verdict(text):
    """Extract APPROVE/DENY from free-form LLM output (default DENY)."""
    upper = (text or '').upper()
    # Negations first: "DO NOT APPROVE" contains APPROVE but means DENY.
    if 'DENY' in upper or 'NOT APPROVE' in upper or "DON'T APPROVE" in upper:
        return False
    if 'APPROVE' in upper:
        return True
    return False


def _http_post_json(url, payload, headers, timeout_s):
    req = urllib.request.Request(
        url, data=json.dumps(payload).encode('utf-8'), headers=headers)
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode('utf-8', 'replace'))


class InterceptLLM(Node):

    def __init__(self):
        super().__init__('intercept_llm')
        self.cb = ReentrantCallbackGroup()

        self.declare_parameter('provider', 'mock')
        self.declare_parameter('model', 'gpt-4o-mini')
        self.declare_parameter('api_key_env', 'OPENAI_API_KEY')
        self.declare_parameter('ollama_url', 'http://localhost:11434')
        # Base URL for ANY OpenAI-compatible Chat Completions endpoint.
        # Point it at DeepSeek / Qwen / GLM / Moonshot / OpenRouter / vLLM /
        # LM Studio / Ollama's /v1 API and they all work through provider=openai
        # (or the matching api_key_env). Must end with /chat/completions path
        # prefix, i.e. "<host>/v1" — the node appends "/chat/completions".
        self.declare_parameter('openai_base_url', 'https://api.openai.com/v1')
        self.declare_parameter('confidence_threshold', 0.85)
        self.declare_parameter('decision_delay_s', 2.0)
        self.declare_parameter('llm_timeout_s', 20.0)
        self.declare_parameter('fallback_to_mock', True)

        self.provider = str(self.get_parameter('provider').value)
        self.model = str(self.get_parameter('model').value)
        self.api_key_env = str(self.get_parameter('api_key_env').value)
        self.ollama_url = str(self.get_parameter('ollama_url').value)
        self.openai_base_url = str(
            self.get_parameter('openai_base_url').value).rstrip('/')
        self.conf_threshold = float(
            self.get_parameter('confidence_threshold').value)
        self.decision_delay = float(self.get_parameter('decision_delay_s').value)
        self.llm_timeout = float(self.get_parameter('llm_timeout_s').value)
        self.fallback_to_mock = bool(
            self.get_parameter('fallback_to_mock').value)

        self.latest_detection = None
        self.vehicle_status = None
        self.pending_since = None

        self.create_subscription(
            MissionState, 'mission_state', self.on_state, 10,
            callback_group=self.cb)
        self.create_subscription(
            IntruderDetection, 'detections', self.on_detection, 10,
            callback_group=self.cb)
        self.create_subscription(
            VehicleStatus, 'vehicle_status', self.on_status, 10,
            callback_group=self.cb)
        self.client = self.create_client(
            RequestInterception, 'request_interception',
            callback_group=self.cb)

        self.poll_timer = self.create_timer(0.5, self.poll, callback_group=self.cb)
        self.get_logger().info(
            'InterceptLLM online - provider=%s model=%s threshold=%.2f '
            'fallback_to_mock=%s'
            % (self.provider, self.model, self.conf_threshold,
               self.fallback_to_mock))

    # ---------- subscriptions ----------
    def on_detection(self, msg):
        self.latest_detection = msg

    def on_status(self, msg):
        self.vehicle_status = msg

    def on_state(self, msg):
        if msg.state == MissionState.DECISION:
            if self.pending_since is None:
                self.pending_since = time.time()
                self.get_logger().info(
                    'DECISION pending - will evaluate in %.1fs'
                    % self.decision_delay)

    # ---------- decision loop ----------
    def poll(self):
        if self.pending_since is None:
            return
        if time.time() - self.pending_since < self.decision_delay:
            return
        self.pending_since = None
        if not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('request_interception service unavailable')
            return

        det = self.latest_detection
        conf = float(det.confidence) if det else 0.0
        approve, how = self._decide(det, conf)

        req = RequestInterception.Request()
        req.approve = bool(approve)
        req.approver = 'llm:%s:%s%s' % (
            self.provider, self.model,
            '' if how == 'llm' else '(%s)' % how)
        fut = self.client.call_async(req)
        fut.add_done_callback(lambda f: self._on_answer(f, conf, approve))

    def _decide(self, det, confidence):
        """Returns (approve: bool, how: str)."""
        if self.provider == 'mock':
            approve = self._mock_policy(det, confidence)
            return approve, 'mock'
        try:
            approve = bool(self._ask_llm(det, confidence))
            return approve, 'llm'
        except Exception as e:  # noqa: BLE001 — never deadlock the mission
            self.get_logger().warn('LLM provider failed: %s' % e)
            if self.fallback_to_mock:
                approve = self._mock_policy(det, confidence)
                self.get_logger().warn(
                    'Falling back to mock policy -> %s'
                    % ('APPROVE' if approve else 'DENY'))
                return approve, 'fallback-mock'
            return False, 'error-deny'

    def _mock_policy(self, det, confidence):
        """Deterministic safety policy (also the fallback)."""
        st = self.vehicle_status
        battery_ok = (st is None) or (float(st.battery_percent) < 0) or (
            float(st.battery_percent) >= 25.0)
        airborne_ok = (st is None) or bool(st.airborne)
        alt_ok = (det is None) or (float(det.altitude) > 5.0)
        approve = (confidence >= self.conf_threshold and battery_ok
                   and airborne_ok and alt_ok)
        self.get_logger().warn(
            '[MockLLM %s] conf=%.2f thr=%.2f batt_ok=%s air_ok=%s alt_ok=%s -> %s'
            % (self.model, confidence, self.conf_threshold, battery_ok,
               airborne_ok, alt_ok, 'APPROVE' if approve else 'DENY'))
        return approve

    # ---------- real providers (stdlib urllib, no extra deps) ----------
    def _context_prompt(self, det, confidence):
        st = self.vehicle_status
        lat = float(det.latitude) if det else 0.0
        lon = float(det.longitude) if det else 0.0
        alt = float(det.altitude) if det else 0.0
        threat = str(det.threat_level) if det else 'UNKNOWN'
        range_m = getattr(det, 'range_m', -1.0) if det else -1.0
        laser = getattr(det, 'laser_locked', False) if det else False
        return DECISION_PROMPT.format(
            conf_threshold=self.conf_threshold,
            confidence=confidence, threat=threat,
            lat=lat, lon=lon, alt=alt,
            range_m=('%.1f' % range_m) if range_m >= 0 else 'unknown',
            laser=bool(laser),
            connected=bool(st.connected) if st else False,
            airborne=bool(st.airborne) if st else False,
            battery=float(st.battery_percent) if st else -1.0,
            own_alt=float(st.relative_altitude_m) if st else 0.0,
            heading=float(st.heading_deg) if st else 0.0)

    def _ask_llm(self, det, confidence):
        """Provider dispatch — raises on any failure (caller falls back)."""
        prompt = self._context_prompt(det, confidence)
        if self.provider == 'ollama':
            return self._ask_ollama(prompt)
        if self.provider == 'openai':
            return self._ask_openai(prompt)
        if self.provider == 'anthropic':
            return self._ask_anthropic(prompt)
        raise NotImplementedError(
            "unknown provider '%s' (mock | ollama | openai | anthropic)"
            % self.provider)

    def _ask_ollama(self, prompt):
        url = self.ollama_url.rstrip('/') + '/api/generate'
        out = _http_post_json(
            url,
            {'model': self.model, 'prompt': prompt, 'stream': False},
            {'Content-Type': 'application/json'},
            self.llm_timeout)
        text = out.get('response', '')
        self.get_logger().warn('[Ollama %s] says: %s' % (self.model, text[:200]))
        return _parse_verdict(text)

    def _ask_openai(self, prompt):
        """OpenAI-compatible chat endpoint (OpenAI, DeepSeek, Qwen, GLM,
        Moonshot, OpenRouter, Groq, Together, Mistral, vLLM, LM Studio,
        Ollama /v1 — anything speaking /chat/completions)."""
        api_key = os.environ.get(self.api_key_env, '')
        if not api_key:
            raise RuntimeError(
                "env var '%s' is empty — export the key for %s"
                % (self.api_key_env, self.openai_base_url))
        out = _http_post_json(
            self.openai_base_url + '/chat/completions',
            {'model': self.model,
             'messages': [{'role': 'user', 'content': prompt}],
             'max_tokens': 60, 'temperature': 0.0},
            {'Content-Type': 'application/json',
             'Authorization': 'Bearer ' + api_key},
            self.llm_timeout)
        text = out['choices'][0]['message']['content']
        self.get_logger().warn(
            '[OpenAI-compat %s @ %s] says: %s'
            % (self.model, self.openai_base_url, text[:200]))
        return _parse_verdict(text)

    def _ask_anthropic(self, prompt):
        api_key = os.environ.get(self.api_key_env, '')
        if not api_key:
            raise RuntimeError(
                "env var '%s' is empty — export your Anthropic key" % self.api_key_env)
        out = _http_post_json(
            'https://api.anthropic.com/v1/messages',
            {'model': self.model, 'max_tokens': 60,
             'messages': [{'role': 'user', 'content': prompt}]},
            {'Content-Type': 'application/json',
             'x-api-key': api_key, 'anthropic-version': '2023-06-01'},
            self.llm_timeout)
        blocks = out.get('content', [])
        text = ' '.join(b.get('text', '') for b in blocks if isinstance(b, dict))
        self.get_logger().warn(
            '[Anthropic %s] says: %s' % (self.model, text[:200]))
        return _parse_verdict(text)

    def _on_answer(self, future, confidence, approve):
        try:
            resp = future.result()
            self.get_logger().info(
                'Decision sent (conf=%.2f approve=%s): %s'
                % (confidence, approve, resp.message))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn('Service call failed: %s' % e)


def main(args=None):
    rclpy.init(args=args)
    node = InterceptLLM()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
