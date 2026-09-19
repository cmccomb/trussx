//! `TrussMe`-compatible model exchange, with explicit Rust extensions.

use super::Truss;
use crate::{
    force, point, BucklingAxis, BucklingSettings, DesignError, Material, ModelIoError, Section,
};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fmt::Write as _, path::Path};

/// Common `TrussMe` file schema plus optional trussx metadata.
#[derive(Serialize, Deserialize)]
struct Model {
    /// Materials, addressed by name.
    materials: Vec<Material>,
    /// Joints in index order.
    joints: Vec<JointRecord>,
    /// Members in index order.
    members: Vec<MemberRecord>,
    /// Rust-specific settings; missing metadata means original `TrussMe` conventions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    trussx: Option<Settings>,
}

/// Settings not represented in the original Python format.
#[derive(Serialize, Deserialize)]
struct Settings {
    /// Gravity acceleration.
    gravity: [f64; 3],
    /// Inertia convention.
    buckling_axis: BucklingAxis,
    /// Per-member orientation and end conditions.
    member_buckling: Vec<BucklingSettings>,
}

/// Serializable joint input; analysis results are never persisted.
#[derive(Serialize, Deserialize)]
struct JointRecord {
    /// Coordinates in m.
    coordinates: [f64; 3],
    /// Applied loads in N.
    loads: [f64; 3],
    /// Translation restraints.
    translation: [bool; 3],
}

/// Serializable member input.
#[derive(Serialize, Deserialize)]
struct MemberRecord {
    /// Starting joint index.
    begin_joint: usize,
    /// Ending joint index.
    end_joint: usize,
    /// Material name.
    material: String,
    /// Shape geometry.
    shape: Section,
}

impl Truss {
    /// Serialize a fully specified design. `TrussMe` fields plus `trussx` metadata preserve
    /// gravity, orientation, and effective lengths. Cached analysis is omitted.
    /// # Errors
    /// Requires designed members and unambiguous material names; rejects invalid geometry.
    pub fn to_json(&self) -> Result<String, ModelIoError> {
        Ok(serde_json::to_string_pretty(&self.to_model()?)?)
    }

    /// Export to the original Python format only when its assumptions can represent this model.
    /// # Errors
    /// Rejects custom sections, directional end conditions, nonstandard gravity, and weak-axis
    /// settings when the two inertias differ. Use `to_json` to preserve Rust extensions.
    #[allow(
        clippy::float_cmp,
        reason = "Strict export must preserve exact model assumptions"
    )]
    pub fn to_trussme_json(&self) -> Result<String, ModelIoError> {
        if self.gravity != [0.0, -9.80665, 0.0] {
            return Err(DesignError("TrussMe requires standard gravity along -Y".into()).into());
        }
        for m in self.members() {
            let section = self
                .member_section(m)
                .ok_or_else(|| DesignError("member needs a section".into()))?;
            let (a, b) = section.principal_inertias();
            if matches!(section, Section::Custom { .. })
                || self.graph[m].buckling != BucklingSettings::default()
                || (self.buckling_axis == BucklingAxis::Weak && a != b)
            {
                return Err(DesignError(
                    "TrussMe cannot preserve this section or directional buckling model".into(),
                )
                .into());
            }
        }
        let mut model = self.to_model()?;
        model.trussx = None;
        Ok(serde_json::to_string_pretty(&model)?)
    }

    /// Read native or `TrussMe` JSON text. Missing `trussx` metadata uses Python gravity
    /// and strong-axis convention; explicitly select Weak to check both directions.
    /// # Errors
    /// Rejects invalid schema, ambiguous materials, bad dimensions, and invalid connectivity.
    pub fn from_json(text: &str) -> Result<Self, ModelIoError> {
        Self::from_model(serde_json::from_str(text)?)
    }

    /// Save model JSON to a file.
    /// # Errors
    /// Returns model validation or filesystem errors.
    pub fn write_json(&self, path: impl AsRef<Path>) -> Result<(), ModelIoError> {
        Ok(std::fs::write(path, self.to_json()?)?)
    }

    /// Read model JSON from a file.
    /// # Errors
    /// Returns filesystem, schema, or model validation errors.
    pub fn read_json(path: impl AsRef<Path>) -> Result<Self, ModelIoError> {
        Self::from_json(&std::fs::read_to_string(path)?)
    }

    /// Convert validated graph inputs to exchange records.
    fn to_model(&self) -> Result<Model, ModelIoError> {
        let mut materials = BTreeMap::new();
        let mut members = Vec::new();
        let index_map = self.node_index_map();
        for id in self.members() {
            let m = &self.graph[id];
            let material = m.material.as_ref().ok_or_else(|| {
                DesignError(format!(
                    "member {id:?} needs set_member_design before export"
                ))
            })?;
            let section = m
                .section
                .as_ref()
                .ok_or_else(|| DesignError("missing section".into()))?;
            material.validate()?;
            section.validate()?;
            self.buckling_directions(id, m.buckling)?;
            if let Some(prior) = materials.insert(material.name.clone(), material.clone()) {
                if prior != *material {
                    return Err(DesignError(format!(
                        "conflicting material name {}",
                        material.name
                    ))
                    .into());
                }
            }
            let (a, b) = self.graph.edge_endpoints(id).expect("valid edge");
            members.push(MemberRecord {
                begin_joint: index_map[&a],
                end_joint: index_map[&b],
                material: material.name.clone(),
                shape: section.clone(),
            });
        }
        let mut joints = Vec::new();
        for j in self.graph.node_weights() {
            let coordinates = [j.position.x, j.position.y, j.position.z];
            let loads = [j.load.x, j.load.y, j.load.z];
            if !coordinates
                .iter()
                .chain(loads.iter())
                .all(|v| v.is_finite())
            {
                return Err(
                    DesignError("joint coordinates and loads must be finite".into()).into(),
                );
            }
            joints.push(JointRecord {
                coordinates,
                loads,
                translation: j.support,
            });
        }
        Ok(Model {
            materials: materials.into_values().collect(),
            joints,
            members,
            trussx: Some(Settings {
                gravity: self.gravity,
                buckling_axis: self.buckling_axis,
                member_buckling: self.graph.edge_weights().map(|m| m.buckling).collect(),
            }),
        })
    }

    /// Build a fresh graph, validating every record before returning it.
    fn from_model(model: Model) -> Result<Self, ModelIoError> {
        let mut result = Self::trussme_compatible();
        let mut materials = BTreeMap::new();
        for material in model.materials {
            material.validate()?;
            if materials.insert(material.name.clone(), material).is_some() {
                return Err(DesignError("duplicate material name".into()).into());
            }
        }
        let mut joints = Vec::new();
        for j in model.joints {
            if !j.coordinates.iter().all(|v| v.is_finite()) {
                return Err(DesignError("joint coordinates must be finite".into()).into());
            }
            let [x, y, z] = j.coordinates;
            let id = result.add_joint(point(x, y, z));
            result.set_support(id, j.translation)?;
            let [x, y, z] = j.loads;
            result.set_load(id, force(x, y, z))?;
            joints.push(id);
        }
        for m in model.members {
            let a = *joints
                .get(m.begin_joint)
                .ok_or_else(|| DesignError("begin_joint out of range".into()))?;
            let b = *joints
                .get(m.end_joint)
                .ok_or_else(|| DesignError("end_joint out of range".into()))?;
            let material = materials
                .get(&m.material)
                .ok_or_else(|| DesignError(format!("unknown material {}", m.material)))?;
            result.add_designed_member(a, b, material.clone(), m.shape)?;
        }
        if let Some(settings) = model.trussx {
            result.set_gravity(settings.gravity)?;
            result.set_buckling_axis(settings.buckling_axis);
            if settings.member_buckling.len() != result.member_count() {
                return Err(DesignError(
                    "buckling settings count differs from member count".into(),
                )
                .into());
            }
            let members: Vec<_> = result.members().collect();
            for (m, buckling) in members.into_iter().zip(settings.member_buckling) {
                result.set_member_buckling(m, buckling)?;
            }
        }
        Ok(result)
    }

    /// Export .trs text with a comment containing native settings. `TrussMe` 0.1 ignores that
    /// comment: use `to_trussme_json` when validating a strict Python-compatible export.
    /// # Errors
    /// Requires a complete model and whitespace-free material names/source references.
    /// # Panics
    /// Panics only if the built-in section serializer violates its schema.
    pub fn to_trs(&self) -> Result<String, ModelIoError> {
        let model = self.to_model()?;
        let mut text = format!("# trussx {}\n", serde_json::to_string(&model.trussx)?);
        for m in model.materials {
            if m.name.contains(char::is_whitespace) || m.source.contains(char::is_whitespace) {
                return Err(DesignError(
                    "TRS names and sources cannot contain whitespace; use JSON".into(),
                )
                .into());
            }
            writeln!(
                text,
                "S\t{}\t{}\t{}\t{}\t{}",
                m.name, m.density, m.elastic_modulus, m.yield_strength, m.source
            )
            .expect("string write");
        }
        for j in &model.joints {
            let [x, y, z] = j.coordinates;
            let [fix_x, fix_y, fix_z] = j.translation;
            writeln!(
                text,
                "J\t{x}\t{y}\t{z}\t{}\t{}\t{}",
                u8::from(fix_x),
                u8::from(fix_y),
                u8::from(fix_z)
            )
            .expect("string write");
        }
        for m in model.members {
            let shape = serde_json::to_value(m.shape)?;
            write!(
                text,
                "M\t{}\t{}\t{}\t{}",
                m.begin_joint,
                m.end_joint,
                m.material,
                shape["name"].as_str().expect("section name")
            )
            .expect("string write");
            for (key, value) in shape["parameters"].as_object().expect("section parameters") {
                write!(text, "\t{key}={value}").expect("string write");
            }
            text.push('\n');
        }
        for (i, j) in model.joints.iter().enumerate() {
            let [x, y, z] = j.loads;
            if j.loads.iter().any(|v| *v != 0.0) {
                writeln!(text, "L\t{i}\t{x}\t{y}\t{z}").expect("string write");
            }
        }
        Ok(text)
    }

    /// Parse .trs text, including original `TrussMe` records and native settings comments.
    /// # Errors
    /// Returns a descriptive error for malformed records or invalid model inputs.
    pub fn from_trs(text: &str) -> Result<Self, ModelIoError> {
        let mut model = Model {
            materials: vec![],
            joints: vec![],
            members: vec![],
            trussx: None,
        };
        let mut loads = Vec::new();
        for (line_index, line) in text.lines().enumerate() {
            let line = line.trim();
            if let Some(settings) = line.strip_prefix("# trussx ") {
                model.trussx = serde_json::from_str(settings)?;
                continue;
            }
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let parts: Vec<_> = line.split_whitespace().collect();
            let bad = || DesignError(format!("invalid TRS record on line {}", line_index + 1));
            // Python float/int accept digit separators, used in TrussMe's example.trs.
            let clean_number = |s: &str| -> Result<String, DesignError> {
                let bytes = s.as_bytes();
                for (i, value) in bytes.iter().enumerate() {
                    if *value == b'_'
                        && (i == 0
                            || i + 1 == bytes.len()
                            || !bytes[i - 1].is_ascii_digit()
                            || !bytes[i + 1].is_ascii_digit())
                    {
                        return Err(bad());
                    }
                }
                Ok(s.replace('_', ""))
            };
            let number = |s: &str| clean_number(s)?.parse::<f64>().map_err(|_| bad());
            let index = |s: &str| clean_number(s)?.parse::<usize>().map_err(|_| bad());
            match parts[0] {
                "S" if parts.len() == 6 => model.materials.push(Material {
                    name: parts[1].into(),
                    density: number(parts[2])?,
                    elastic_modulus: number(parts[3])?,
                    yield_strength: number(parts[4])?,
                    source: parts[5].into(),
                }),
                "J" if parts.len() == 7 => {
                    let mut translation = [false; 3];
                    for i in 0..3 {
                        translation[i] = match parts[4 + i] {
                            "0" => false,
                            "1" => true,
                            _ => return Err(bad().into()),
                        };
                    }
                    model.joints.push(JointRecord {
                        coordinates: [number(parts[1])?, number(parts[2])?, number(parts[3])?],
                        loads: [0.0; 3],
                        translation,
                    });
                }
                "L" if parts.len() == 5 => loads.push((
                    index(parts[1])?,
                    [number(parts[2])?, number(parts[3])?, number(parts[4])?],
                )),
                "M" if parts.len() >= 6 => {
                    let mut parameters = serde_json::Map::new();
                    for parameter in &parts[5..] {
                        let (key, value) = parameter.split_once('=').ok_or_else(bad)?;
                        let value = number(value)?;
                        if !value.is_finite()
                            || parameters
                                .insert(key.into(), serde_json::json!(value))
                                .is_some()
                        {
                            return Err(bad().into());
                        }
                    }
                    let shape = serde_json::from_value(
                        serde_json::json!({"name":parts[4],"parameters":parameters}),
                    )?;
                    model.members.push(MemberRecord {
                        begin_joint: index(parts[1])?,
                        end_joint: index(parts[2])?,
                        material: parts[3].into(),
                        shape,
                    });
                }
                _ => return Err(bad().into()),
            }
        }
        for (i, load) in loads {
            model
                .joints
                .get_mut(i)
                .ok_or_else(|| DesignError("load joint out of range".into()))?
                .loads = load;
        }
        Self::from_model(model)
    }

    /// Read a .trs file.
    /// # Errors
    /// Returns filesystem, syntax, or model errors.
    pub fn read_trs(path: impl AsRef<Path>) -> Result<Self, ModelIoError> {
        Self::from_trs(&std::fs::read_to_string(path)?)
    }

    /// Write a .trs file.
    /// # Errors
    /// Returns model or filesystem errors.
    pub fn write_trs(&self, path: impl AsRef<Path>) -> Result<(), ModelIoError> {
        Ok(std::fs::write(path, self.to_trs()?)?)
    }
}
