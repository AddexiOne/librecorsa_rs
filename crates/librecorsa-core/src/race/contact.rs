//! Car-to-car contact (`contact-box.ts` in spirit): each car is two discs along its length; overlapping discs are
//! pushed apart by mass and exchange an impulse along the contact normal, with restitution and friction, a yaw kick
//! from the off-centre hit and a little damage.

use super::Competitor;
use crate::math::Vec2;
use crate::track::Track;

const RESTITUTION: f64 = 0.25;
const FRICTION: f64 = 0.3;

fn discs(c: &Competitor) -> [(Vec2, f64); 2] {
    let v = &c.vehicle;
    let f = v.forward();
    let r = 0.5 * v.spec.width;
    let off = 0.5 * v.spec.length - r;
    [(v.pos + f * off, r), (v.pos - f * off, r)]
}

pub fn resolve(cars: &mut [Competitor], track: &Track) {
    let n = cars.len();
    for i in 0..n {
        for j in (i + 1)..n {
            if cars[i].retired || cars[j].retired {
                continue;
            }
            // Cheap reject on track distance
            if track.delta(cars[i].vehicle.s, cars[j].vehicle.s).abs() > 12.0 {
                continue;
            }
            let di = discs(&cars[i]);
            let dj = discs(&cars[j]);
            let mut worst: Option<(Vec2, Vec2, f64)> = None; // contact point, normal (i → j), depth
            for (pa, ra) in di {
                for (pb, rb) in dj {
                    let d = pb - pa;
                    let dist = d.length();
                    let depth = ra + rb - dist;
                    if depth > 0.0 && worst.map(|w| depth > w.2).unwrap_or(true) {
                        let nrm = if dist > 1e-6 { d * (1.0 / dist) } else { cars[i].vehicle.forward().right() };
                        worst = Some((pa + nrm * ra, nrm, depth));
                    }
                }
            }
            let Some((point, nrm, depth)) = worst else { continue };
            let (mi, mj) = (cars[i].vehicle.mass(), cars[j].vehicle.mass());
            let inv_i = 1.0 / mi;
            let inv_j = 1.0 / mj;
            let share_i = inv_i / (inv_i + inv_j);
            cars[i].vehicle.pos = cars[i].vehicle.pos - nrm * (depth * share_i);
            cars[j].vehicle.pos = cars[j].vehicle.pos + nrm * (depth * (1.0 - share_i));
            let vi = cars[i].vehicle.velocity();
            let vj = cars[j].vehicle.velocity();
            let rel = vj - vi;
            let vn = rel.dot(nrm);
            if vn >= 0.0 {
                continue;
            }
            let jn = -(1.0 + RESTITUTION) * vn / (inv_i + inv_j);
            let tangent = rel - nrm * vn;
            let jt = if tangent.length() > 1e-6 { (tangent.length() / (inv_i + inv_j)).min(FRICTION * jn) } else { 0.0 };
            let t_dir = if tangent.length() > 1e-6 { tangent.normalized() } else { Vec2::ZERO };
            let impulse = nrm * jn + t_dir * jt;
            for (k, sign, inv) in [(i, -1.0, inv_i), (j, 1.0, inv_j)] {
                let v = &mut cars[k].vehicle;
                let dv = impulse * (sign * inv);
                let newv = v.velocity() + dv;
                let f = v.forward();
                v.vx = newv.dot(f);
                v.vy = newv.dot(f.right());
                // Yaw kick from a hit away from the centre of mass
                let arm = point - v.pos;
                v.yaw_rate += arm.cross(impulse * sign) / v.spec.inertia_yaw * 0.6;
                v.wall_impact = v.wall_impact.max(jn * inv);
                v.damage = (v.damage + (jn * inv).powi(2) * 0.0004).min(1.0);
            }
        }
    }
}
