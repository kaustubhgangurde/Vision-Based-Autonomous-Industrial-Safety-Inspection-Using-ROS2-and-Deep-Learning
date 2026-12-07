#!/usr/bin/env python3
"""Write JSON and HTML mission reports."""
import html
import json
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class InspectionReportWriter(Node):
    def __init__(self):
        super().__init__('inspection_report_writer')
        self.declare_parameter('output_directory', str(Path.home() / 'inspection_reports'))
        self.output_dir = Path(self.get_parameter('output_directory').value).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.mission_status = 'RUNNING'
        self.hazards = {}
        self.latest_telemetry = {}
        self.create_subscription(String, '/inspection/status', self._on_status, 10)
        self.create_subscription(String, '/inspection/detected_hazards', self._on_hazards, 10)
        self.create_subscription(String, '/inspection/telemetry', self._on_telemetry, 10)

    def _on_hazards(self, msg):
        try:
            items = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warning('Malformed hazard JSON ignored: ' + str(exc))
            return
        if not isinstance(items, list):
            return
        for item in items:
            if not isinstance(item, dict) or 'map_x' not in item or 'map_y' not in item:
                continue
            key = (item.get('label', 'candidate'),
                   round(float(item['map_x']), 1), round(float(item['map_y']), 1))
            self.hazards[key] = item

    def _on_telemetry(self, msg):
        try:
            self.latest_telemetry = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning('Malformed telemetry ignored.')

    def _on_status(self, msg):
        self.mission_status = msg.data
        if msg.data.startswith(('MISSION_COMPLETE', 'MISSION_FAILED')):
            self._write_report()

    def _write_report(self):
        created = datetime.now(timezone.utc).isoformat()
        candidates = list(self.hazards.values())
        report = {
            'generated_at_utc': created,
            'mission_status': self.mission_status,
            'candidate_count': len(candidates),
            'candidate_detections': candidates,
            'latest_environment_telemetry': self.latest_telemetry,
            'scope_note': 'HSV + RGB-D detections are color candidates, not validated safety classifications.'
        }
        json_path = self.output_dir / 'inspection_report.json'
        html_path = self.output_dir / 'inspection_report.html'
        json_path.write_text(json.dumps(report, indent=2), encoding='utf-8')
        rows = []
        for item in candidates:
            rows.append('<tr><td>' + html.escape(str(item.get('label', ''))) +
                        '</td><td>' + html.escape(str(item.get('map_x'))) + ', ' +
                        html.escape(str(item.get('map_y'))) + '</td><td>' +
                        html.escape(str(item.get('depth_m'))) + '</td></tr>')
        document = (
            '<!doctype html><html><head><meta charset="utf-8"><title>Inspection report</title>'
            '<style>body{font-family:system-ui;margin:2rem;background:#101827;color:#e5e7eb}'
            'table{border-collapse:collapse;width:100%}td,th{padding:.7rem;border-bottom:1px solid #475569;text-align:left}'
            '.note{color:#fbbf24}</style></head><body><h1>Industrial inspection report</h1>' +
            '<p>Generated UTC: ' + html.escape(created) + '</p><p>Status: ' +
            html.escape(self.mission_status) + '</p><p>Mapped candidates: ' + str(len(candidates)) +
            '</p><p class="note">Color candidates are not verified hazard diagnoses.</p>' +
            '<table><thead><tr><th>Candidate</th><th>Map XY (m)</th><th>Depth (m)</th></tr></thead><tbody>' +
            ''.join(rows) + '</tbody></table></body></html>'
        )
        html_path.write_text(document, encoding='utf-8')
        self.get_logger().info('Inspection reports written: ' + str(json_path))


def main(args=None):
    rclpy.init(args=args)
    node = InspectionReportWriter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
