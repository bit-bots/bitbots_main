//! Parsing and formatting of `rmw_zenoh_cpp` (ROS 2 Jazzy) liveliness tokens and key expressions.
//!
//! Node token (9 segments):
//!   `@ros2_lv/<domain>/<zid>/<nid>/<eid>/NN/<enclave>/<ns>/<node>`
//! Entity token (13 segments):
//!   `@ros2_lv/<domain>/<zid>/<nid>/<eid>/<kind>/<enclave>/<ns>/<node>/<mangled_name>/<type>/<hash>/<qos>`

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EntityKind {
    Node,
    Publisher,
    Subscriber,
    ServiceServer,
    ServiceClient,
}

impl EntityKind {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "NN" => Some(Self::Node),
            "MP" => Some(Self::Publisher),
            "MS" => Some(Self::Subscriber),
            "SS" => Some(Self::ServiceServer),
            "SC" => Some(Self::ServiceClient),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Node => "NN",
            Self::Publisher => "MP",
            Self::Subscriber => "MS",
            Self::ServiceServer => "SS",
            Self::ServiceClient => "SC",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ReliabilityKind {
    Reliable,
    BestEffort,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DurabilityKind {
    Volatile,
    TransientLocal,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ParsedQos {
    pub reliability: ReliabilityKind,
    pub durability: DurabilityKind,
    pub history_depth: usize,
    pub raw: String,
}

impl ParsedQos {
    /// Parse the `rmw_zenoh_cpp` Jazzy QoS string:
    /// `<reliability>:<durability>:<history_kind>,<history_depth>:<deadline>:<lifespan>:<liveliness>`
    pub fn parse(raw: &str) -> Self {
        let parts: Vec<&str> = raw.split(':').collect();
        let reliability = match parts.first().copied().unwrap_or("") {
            "2" => ReliabilityKind::BestEffort,
            _ => ReliabilityKind::Reliable,
        };
        let durability = match parts.get(1).copied().unwrap_or("") {
            "1" => DurabilityKind::TransientLocal,
            _ => DurabilityKind::Volatile,
        };
        let history_depth = parts
            .get(2)
            .and_then(|h| {
                let mut it = h.split(',');
                let kind = it.next().unwrap_or("");
                let depth = it.next().and_then(|d| d.parse::<usize>().ok());
                match kind {
                    "2" => Some(64), // KEEP_ALL
                    _ => depth.map(|d| d.clamp(1, 256)),
                }
            })
            .unwrap_or(10);

        Self {
            reliability,
            durability,
            history_depth,
            raw: raw.to_string(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EntityLiveliness {
    pub domain_id: u32,
    pub zid: String,
    pub kind: EntityKind,
    pub topic: String,
    pub type_name: String,
    pub type_hash: String,
    pub qos: ParsedQos,
}

/// `rmw_zenoh_cpp` escapes `/` as `%` inside liveliness key expression segments.
pub fn mangle_name(name: &str) -> String {
    let with_slash = if name.starts_with('/') {
        name.to_string()
    } else {
        format!("/{name}")
    };
    with_slash.replace('/', "%")
}

pub fn demangle_name(mangled: &str) -> String {
    mangled.replace('%', "/")
}

/// Parse an `rmw_zenoh_cpp` entity liveliness key expression (`MP`, `MS`, `SS`, `SC`).
/// Returns `None` for node tokens (`NN`) or malformed tokens.
pub fn parse_entity_liveliness(keyexpr: &str) -> Option<EntityLiveliness> {
    let parts: Vec<&str> = keyexpr.split('/').collect();
    if parts.len() != 13 || parts[0] != "@ros2_lv" {
        return None;
    }
    let domain_id = parts[1].parse::<u32>().ok()?;
    let zid = parts[2].to_string();
    let kind = EntityKind::parse(parts[5])?;
    if kind == EntityKind::Node {
        return None;
    }
    let topic = demangle_name(parts[9]);
    let type_name = parts[10].to_string();
    let type_hash = parts[11].to_string();
    let qos = ParsedQos::parse(parts[12]);

    Some(EntityLiveliness {
        domain_id,
        zid,
        kind,
        topic,
        type_name,
        type_hash,
        qos,
    })
}

pub fn format_node_token(
    domain_id: u32,
    zid: &str,
    node_id: u32,
    entity_id: u32,
    node_name: &str,
) -> String {
    format!("@ros2_lv/{domain_id}/{zid}/{node_id}/{entity_id}/NN/%/%/{node_name}")
}

#[allow(clippy::too_many_arguments)]
pub fn format_entity_token(
    domain_id: u32,
    zid: &str,
    node_id: u32,
    entity_id: u32,
    kind: EntityKind,
    node_name: &str,
    topic: &str,
    type_name: &str,
    type_hash: &str,
    qos_raw: &str,
) -> String {
    let mangled = mangle_name(topic);
    let kind_str = kind.as_str();
    format!(
        "@ros2_lv/{domain_id}/{zid}/{node_id}/{entity_id}/{kind_str}/%/%/{node_name}/{mangled}/{type_name}/{type_hash}/{qos_raw}"
    )
}

/// Build the Zenoh data/service key expression used by `rmw_zenoh_cpp`:
/// `<domain_id>/<topic_without_leading_slash>/<type_name>/<type_hash>`
pub fn data_keyexpr(domain_id: u32, topic: &str, type_name: &str, type_hash: &str) -> String {
    let clean = topic.trim_start_matches('/');
    format!("{domain_id}/{clean}/{type_name}/{type_hash}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_format_publisher_token() {
        let token = "@ros2_lv/0/abc123/0/5/MP/%/%/sim_interface/%robot11%ground_truth%pose/geometry_msgs::msg::dds_::PoseStamped_/RIHS01_deadbeef/2:2:1,10:,:,:,,";
        let parsed = parse_entity_liveliness(token).expect("valid MP token");
        assert_eq!(parsed.domain_id, 0);
        assert_eq!(parsed.zid, "abc123");
        assert_eq!(parsed.kind, EntityKind::Publisher);
        assert_eq!(parsed.topic, "/robot11/ground_truth/pose");
        assert_eq!(parsed.type_name, "geometry_msgs::msg::dds_::PoseStamped_");
        assert_eq!(parsed.type_hash, "RIHS01_deadbeef");
        assert_eq!(parsed.qos.reliability, ReliabilityKind::BestEffort);
        assert_eq!(parsed.qos.durability, DurabilityKind::Volatile);
        assert_eq!(parsed.qos.history_depth, 10);

        let dk = data_keyexpr(
            11,
            "/ground_truth/pose",
            &parsed.type_name,
            &parsed.type_hash,
        );
        assert_eq!(
            dk,
            "11/ground_truth/pose/geometry_msgs::msg::dds_::PoseStamped_/RIHS01_deadbeef"
        );
    }

    #[test]
    fn parse_transient_local_qos() {
        let qos = ParsedQos::parse("1:1:1,1:,:,:,,");
        assert_eq!(qos.reliability, ReliabilityKind::Reliable);
        assert_eq!(qos.durability, DurabilityKind::TransientLocal);
        assert_eq!(qos.history_depth, 1);

        let default_qos = ParsedQos::parse("::,:,:,,");
        assert_eq!(default_qos.reliability, ReliabilityKind::Reliable);
        assert_eq!(default_qos.durability, DurabilityKind::Volatile);
    }
}
