"""Book I: construct models from geometry, then reuse them in books II/III.

SI units; all joints below are revolute. No robot library is required.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def serial_fk(q, base, axes, links, *, return_points=False):
    """Rotate about local axis, then translate by the rotated local link.

    axes/links: (n,3), unit axes; base: world translation, identity base rotation.
    Return world TCP transform and [linear; angular] geometric Jacobian.
    Points include base and each link endpoint, for capsule scene queries.
    """
    q, base, axes, links = map(lambda v: np.asarray(v, float), (q, base, axes, links))
    n = len(q)
    if (q.shape != (n,) or base.shape != (3,) or axes.shape != (n, 3)
            or links.shape != (n, 3) or not all(np.all(np.isfinite(v)) for v in (q, base, axes, links))
            or not np.allclose(np.linalg.norm(axes, axis=1), 1, atol=1e-12)):
        raise ValueError('finite joint vector, base, unit axes and matching links required')
    R, p = np.eye(3), base.copy()
    origins, world_axes, points = [], [], [p.copy()]
    for angle, axis, link in zip(q, axes, links):
        origins.append(p.copy())
        world_axes.append(R @ axis)
        R = R @ Rotation.from_rotvec(axis * angle).as_matrix()
        p = p + R @ link
        points.append(p.copy())
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    J = np.column_stack([np.r_[np.cross(a, p-o), a] for a, o in zip(world_axes, origins)])
    return (T, J, np.asarray(points)) if return_points else (T, J)


def planar_2r(q, lengths=(.5, .5), base=(0., 0.)):
    """Independent trigonometric FK and position Jacobian, for first derivation."""
    a, b = np.asarray(q, float)
    l1, l2 = lengths
    p = np.asarray(base) + [l1*np.cos(a)+l2*np.cos(a+b), l1*np.sin(a)+l2*np.sin(a+b)]
    J = np.array([[-l1*np.sin(a)-l2*np.sin(a+b), -l2*np.sin(a+b)],
                  [l1*np.cos(a)+l2*np.cos(a+b), l2*np.cos(a+b)]])
    return p, J


def two_link_dynamics(q, dq, lengths=(.5, .5), masses=(2., 1.), gravity=9.81):
    """Uniform rods in a vertical plane, q1 measured from horizontal.

    Return M, Coriolis/centrifugal vector c, gravity vector g. No friction.
    """
    a, b = np.asarray(q, float)
    da, db = np.asarray(dq, float)
    l1, l2 = lengths
    m1, m2 = masses
    if min(l1, l2, m1, m2) <= 0:
        raise ValueError('positive lengths and masses required')
    r1, r2 = l1/2, l2/2
    i1, i2 = m1*l1*l1/12, m2*l2*l2/12
    A = i1+m1*r1*r1+i2+m2*(l1*l1+r2*r2)
    B, D = m2*l1*r2, i2+m2*r2*r2
    M = np.array([[A+2*B*np.cos(b), D+B*np.cos(b)], [D+B*np.cos(b), D]])
    c = B*np.sin(b)*np.array([-2*da*db-db*db, da*da])
    g = gravity*np.array([(m1*r1+m2*l1)*np.cos(a)+m2*r2*np.cos(a+b), m2*r2*np.cos(a+b)])
    return M, c, g


def two_link_energy(q, dq, lengths=(.5, .5), masses=(2., 1.), gravity=9.81):
    """Energy from COM point velocities, independent of the assembled M/c/g."""
    a, b = q
    da, db = dq
    l1, l2 = lengths
    m1, m2 = masses
    e = lambda x: np.array([np.cos(x), np.sin(x)])
    et = lambda x: np.array([-np.sin(x), np.cos(x)])
    p1, p2 = l1/2*e(a), l1*e(a)+l2/2*e(a+b)
    v1, v2 = l1/2*et(a)*da, l1*et(a)*da+l2/2*et(a+b)*(da+db)
    kinetic = .5*m1*(v1@v1)+.5*m2*(v2@v2)+m1*l1*l1/24*da*da+m2*l2*l2/24*(da+db)**2
    potential = gravity*(m1*p1[1]+m2*p2[1])
    return kinetic, potential


if __name__ == '__main__':
    q = np.array([0., np.pi/2])
    p, J = planar_2r(q)
    print('p, J:', p, J, sep='\n')
    M, c, g = two_link_dynamics(q, [.2, -.1])
    print('M, c, g:', M, c, g, sep='\n')
