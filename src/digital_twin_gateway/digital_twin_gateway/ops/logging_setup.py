"""Structured JSON logs for the Gateway (one object per line on stderr): timestamp, level, logger, message and
the record's ``extra`` fields (event type, ids, actor...). Secrets never reach a log record: settings hold them
as SecretStr, the audit trail strips secret-named keys, and request bodies are never logged.
Set TWIN_LOG_FORMAT=text for the previous plain format."""
from datetime import datetime, timezone
import json
import logging
import os
import re

STANDARD = set(vars(logging.LogRecord('', 0, '', 0, '', (), None))) | {'message', 'asctime', 'taskName'}


class JsonFormatter(logging.Formatter):
    def format(self, record):
        out = {'ts': datetime.fromtimestamp(record.created, timezone.utc).isoformat(timespec='milliseconds'), 'level': record.levelname,
               'logger': record.name, 'message': record.getMessage()}
        for k, v in vars(record).items():
            if k not in STANDARD and not k.startswith('_'):
                out[k] = v if isinstance(v, (str, int, float, bool, type(None))) else str(v)
        if record.exc_info:
            out['exception'] = self.formatException(record.exc_info)
        return json.dumps(out, ensure_ascii=False)


_configured = False
SECRET_QUERY = re.compile(r'([?&](?:token|access_token|password|secret)=)[^&\s"\']+', re.IGNORECASE)


class RedactSecrets(logging.Filter):
    """Removes credentials from URLs in log records. Browsers cannot set headers on a WebSocket, so the render
    worker and the console pass the service token or session as ``?token=``; uvicorn logs the full request line
    (``uvicorn.error`` for WebSocket accepts, ``uvicorn.access`` for HTTP). Found in acceptance C, 2026-12-07."""

    def filter(self, record):
        if isinstance(record.msg, str) and SECRET_QUERY.search(record.msg):
            record.msg = SECRET_QUERY.sub(r'\1[redacted]', record.msg)
        if record.args:
            args = record.args if isinstance(record.args, tuple) else (record.args,)
            if any(isinstance(a, str) and SECRET_QUERY.search(a) for a in args):
                cleaned = tuple(SECRET_QUERY.sub(r'\1[redacted]', a) if isinstance(a, str) else a for a in args)
                record.args = cleaned if isinstance(record.args, tuple) else cleaned[0]
        return True


def redact_server_logs():
    """Install the redaction on the server loggers (idempotent; survives uvicorn's dictConfig, which keeps filters)."""
    for name in ('uvicorn', 'uvicorn.error', 'uvicorn.access', 'atlas'):
        logger = logging.getLogger(name)
        if not any(isinstance(f, RedactSecrets) for f in logger.filters):
            logger.addFilter(RedactSecrets())


def configure_logging(level=None):
    global _configured
    redact_server_logs()
    if _configured or os.environ.get('TWIN_LOG_FORMAT', 'json') != 'json':
        return
    handler = logging.StreamHandler()
    handler.setFormatter(JsonFormatter())
    for name in ('atlas', 'atlas.ops', 'atlas.auth', 'atlas.alerts', 'atlas.events', 'atlas.db', 'atlas.media'):
        logging.getLogger(name).propagate = name != 'atlas'
    root = logging.getLogger('atlas')
    root.handlers[:] = [handler]
    root.setLevel(level or os.environ.get('TWIN_LOG_LEVEL', 'INFO'))
    root.propagate = False
    _configured = True
