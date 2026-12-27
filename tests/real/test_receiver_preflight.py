from types import SimpleNamespace as NS
import pytest
from cooking.real.receiver_preflight import motion_connection_ready, resolve_routes, subscription_identity



def test_auto_routes_legacy_manual_only():
    assert resolve_routes('/omi/action/decision','/omi/controller_test/decision') == '/omi/controller_test/decision'
    with pytest.raises(ValueError,match='mismatch'):
        resolve_routes('/omi/action/decision','/omi/controller_test/decision','/omi/action/manual_decision')
    with pytest.raises(ValueError):resolve_routes('/omi/action/decision','/omi/action/decision')
    with pytest.raises(ValueError):resolve_routes('/other','/manual')


def test_motion_preflight_requires_both_receiver_authorizations():
    assert motion_connection_ready([NS(type=1, bool_value=True), NS(type=1, bool_value=True)])
    assert not motion_connection_ready([NS(type=1, bool_value=True), NS(type=1, bool_value=False)])
    assert not motion_connection_ready([NS(type=0, bool_value=True), NS(type=1, bool_value=True)])
    assert not motion_connection_ready([])


def endpoint(name='delta_ctrl_node', namespace='/', type_='std_msgs/msg/Float64MultiArray'):
    return NS(node_name=name, node_namespace=namespace, topic_type=type_)


def test_named_receiver_remains_default_requirement():
    assert subscription_identity([endpoint()]) == 'node_name'
    unknown = endpoint('_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_')
    assert subscription_identity([unknown]) is None
    assert subscription_identity([unknown], allow_anonymous=True) == 'unique_topic_type'


@pytest.mark.parametrize('endpoints', [
    [], [endpoint('other_controller')], [endpoint(namespace='/other')],
    [endpoint('_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_', 'std_msgs/msg/String')],
    [endpoint('_NODE_NAME_UNKNOWN_', '/')],
    [endpoint('_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_')]*2,
    [endpoint('_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_'), endpoint('other_controller')],
])
def test_anonymous_fallback_rejects_wrong_or_ambiguous_receiver(endpoints):
    assert subscription_identity(endpoints, allow_anonymous=True) is None
