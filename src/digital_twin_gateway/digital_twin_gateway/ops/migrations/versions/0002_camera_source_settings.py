"""camera source settings (Phase 15)

Per-camera perception settings persisted by the Gateway (inference on/off, rates, preview quality, occupancy
contribution, image size, confidence threshold): operator choices that survive restarts. Empty = the perception
service's profile defaults. Onboard source labels seeded by 0001 ('Câmera embarcada AMR_01') are renamed to the
catalogue's convention ('AMR-01 · Câmera embarcada') where an operator has not edited them.

Revision ID: 0002
Revises: 0001
Create Date: 2026-12-07 15:00:00
"""
from alembic import op
import sqlalchemy as sa
from sqlalchemy.dialects import postgresql

revision = '0002'
down_revision = '0001'
branch_labels = None
depends_on = None

JSON = sa.JSON().with_variant(postgresql.JSONB(astext_type=sa.Text()), 'postgresql')


def upgrade():
    with op.batch_alter_table('camera_sources') as batch:
        batch.add_column(sa.Column('settings', JSON, nullable=False, server_default=sa.text("'{}'")))
    sources = sa.table('camera_sources', sa.column('id', sa.String), sa.column('kind', sa.String), sa.column('label', sa.String),
                       sa.column('version', sa.Integer))
    conn = op.get_bind()
    for sid, label, version in conn.execute(sa.select(sources.c.id, sources.c.label, sources.c.version).where(sources.c.kind == 'sim_onboard')):
        robot = sid.split(':', 1)[-1]
        if version == 1 and label == f'Câmera embarcada {robot.upper()}':
            conn.execute(sources.update().where(sources.c.id == sid).values(label=f'{robot.upper().replace("_", "-")} · Câmera embarcada'))


def downgrade():
    with op.batch_alter_table('camera_sources') as batch:
        batch.drop_column('settings')
