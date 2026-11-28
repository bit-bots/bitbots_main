//! `bb`: command line tools of the Bit-Bots stack.

mod record;
mod tools;

use std::{collections::BTreeMap, path::PathBuf};

use anyhow::Result;
use bitbots_core::{Context, Node, NodeOptions, context::ContextOptions};
use clap::{Parser, Subcommand};

#[derive(Parser)]
#[command(name = "bb", version, about = "Bit-Bots command line tools")]
struct Cli {
    /// Use simulation time from /clock (affects recording timestamps and latency measurements)
    #[arg(long, global = true)]
    use_sim_time: bool,
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Topics: list, info, echo, pub, hz, bw, latency
    #[command(subcommand)]
    Topic(TopicCmd),
    /// Nodes: list, info
    #[command(subcommand)]
    Node(NodeCmd),
    /// Data flow between nodes with rates, bandwidth and latencies
    Graph {
        #[arg(long)]
        json: bool,
        /// Keep updating
        #[arg(short, long)]
        watch: bool,
    },
    /// Node parameters and the global blackboard (`/parameter_blackboard`)
    #[command(subcommand)]
    Param(ParamCmd),
    /// Services: list, call
    #[command(subcommand)]
    Service(ServiceCmd),
    /// Message types: list, show
    #[command(subcommand)]
    Interface(InterfaceCmd),
    /// Records topics into an MCAP file (readable by Foxglove and Lichtblick)
    Record(record::RecordArgs),
    /// Plays an MCAP recording
    Play(record::PlayArgs),
    /// Shows the content of an MCAP recording
    Info { file: PathBuf },
    /// Runs a zenoh router (needed for discovery between processes, like rmw_zenohd)
    Router {
        /// Endpoints to listen on (default tcp/[::]:7447)
        #[arg(long)]
        listen: Vec<String>,
    },
    /// Starts a launch file: `bb launch <package> <file> [name:=value ...]` or `bb launch <path> [...]`
    Launch {
        package_or_path: String,
        /// Launch file within the package and launch arguments (`name:=value`)
        rest: Vec<String>,
        /// Only print the processes that would be started
        #[arg(long)]
        print: bool,
    },
}

#[derive(Subcommand)]
enum TopicCmd {
    List {
        #[arg(short, long)]
        verbose: bool,
    },
    Info {
        topic: String,
    },
    /// Prints messages as YAML
    Echo {
        topic: String,
        #[arg(long)]
        once: bool,
        /// Only print this field (dotted path, e.g. pose.position)
        #[arg(short, long)]
        field: Option<String>,
        /// Truncate arrays longer than this (0 = never)
        #[arg(long, default_value_t = 16)]
        max_array: usize,
        /// One JSON object per line
        #[arg(long)]
        json: bool,
    },
    /// Publishes a message given as YAML/JSON, e.g. `bb topic pub /cmd_vel geometry_msgs.Twist '{linear: {x: 0.1}}'`
    Pub {
        topic: String,
        type_name: String,
        #[arg(default_value = "{}")]
        data: String,
        /// Publishing rate in Hz (publishes once if not given)
        #[arg(short, long)]
        rate: Option<f64>,
        /// Number of messages
        #[arg(short = 't', long)]
        times: Option<usize>,
        /// Publish latched and keep running
        #[arg(long)]
        latched: bool,
        /// Set `header.stamp` to the current time for every message
        #[arg(long)]
        stamp: bool,
    },
    /// Measures the publishing rate
    Hz {
        topic: String,
        #[arg(short, long, default_value_t = 1000)]
        window: usize,
    },
    /// Measures the bandwidth
    Bw {
        topic: String,
        #[arg(short, long, default_value_t = 1000)]
        window: usize,
    },
    /// Measures transport latency and latency since the header stamp
    Latency {
        topic: String,
        #[arg(short, long, default_value_t = 1000)]
        window: usize,
    },
}

#[derive(Subcommand)]
enum NodeCmd {
    List,
    Info { node: String },
}

#[derive(Subcommand)]
enum ParamCmd {
    /// Lists parameters with descriptions and constraints
    List {
        #[arg(default_value = "/parameter_blackboard")]
        node: String,
    },
    Get {
        node: String,
        path: String,
    },
    /// Sets a parameter (value is parsed as YAML)
    Set {
        node: String,
        path: String,
        value: String,
    },
    /// Prints all values as parameter file
    Dump {
        #[arg(default_value = "/parameter_blackboard")]
        node: String,
    },
}

#[derive(Subcommand)]
enum ServiceCmd {
    List,
    /// Calls a service, e.g. `bb service call /reset_localization bitbots_localization.ResetFilter '{init_mode: 4}'`
    Call {
        name: String,
        type_name: String,
        #[arg(default_value = "{}")]
        data: String,
        #[arg(long, default_value_t = 10.0)]
        timeout: f64,
    },
}

#[derive(Subcommand)]
enum InterfaceCmd {
    List { filter: Option<String> },
    Show { type_name: String },
}

fn main() -> Result<()> {
    // Behave like a normal CLI tool when the output is piped into e.g. `head`
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_DFL);
    }
    let cli = Cli::parse();
    // Tools that do not need the middleware
    match &cli.command {
        Command::Info { file } => return record::info(file),
        Command::Interface(InterfaceCmd::List { filter }) => {
            tools::interface_list(filter.as_deref());
            return Ok(());
        }
        Command::Interface(InterfaceCmd::Show { type_name }) => {
            print!("{}", bitbots_core::dynamic::describe(type_name)?);
            return Ok(());
        }
        Command::Launch { package_or_path, rest, print } => {
            let (file, args): (Vec<&String>, Vec<&String>) = rest.iter().partition(|a| !a.contains(":="));
            let path = bitbots_launch::resolve_launch_file(package_or_path, file.first().map(|s| s.as_str()))?;
            let args: BTreeMap<String, String> =
                args.iter().filter_map(|a| a.split_once(":=")).map(|(k, v)| (k.to_string(), v.to_string())).collect();
            let specs = bitbots_launch::load(&path, &args)?;
            if *print {
                bitbots_launch::print(&specs);
                return Ok(());
            }
            let runtime = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build()?;
            return runtime.block_on(bitbots_launch::run(specs));
        }
        _ => {}
    }

    bitbots_core::log::init_stderr("warn");
    let runtime = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build()?;
    runtime.block_on(async move {
        if let Command::Router { listen } = cli.command {
            return tools::router(listen).await;
        }
        let ctx =
            Context::new(ContextOptions { use_sim_time: Some(cli.use_sim_time), tool: true, ..Default::default() })
                .await?;
        let mut options = NodeOptions::new(&format!("bb_cli_{}", std::process::id()));
        options.language = "cli";
        let node = Node::new(&ctx, options).await?;
        match cli.command {
            Command::Topic(cmd) => match cmd {
                TopicCmd::List { verbose } => tools::topic_list(&node, verbose).await,
                TopicCmd::Info { topic } => tools::topic_info(&node, &topic).await,
                TopicCmd::Echo { topic, once, field, max_array, json } => {
                    tools::echo(&node, &topic, once, field.as_deref(), max_array, json).await
                }
                TopicCmd::Pub { topic, type_name, data, rate, times, latched, stamp } => {
                    tools::publish(&node, &topic, &type_name, &data, rate, times, latched, stamp).await
                }
                TopicCmd::Hz { topic, window } => tools::measure(&node, &topic, tools::Measure::Rate, window).await,
                TopicCmd::Bw { topic, window } => {
                    tools::measure(&node, &topic, tools::Measure::Bandwidth, window).await
                }
                TopicCmd::Latency { topic, window } => {
                    tools::measure(&node, &topic, tools::Measure::Latency, window).await
                }
            },
            Command::Node(NodeCmd::List) => tools::node_list(&node).await,
            Command::Node(NodeCmd::Info { node: name }) => tools::node_info(&node, &name).await,
            Command::Graph { json, watch } => tools::graph_cmd(&node, json, watch).await,
            Command::Param(cmd) => match cmd {
                ParamCmd::List { node: target } => tools::param_list(&node, &target).await,
                ParamCmd::Get { node: target, path } => tools::param_get(&node, &target, &path).await,
                ParamCmd::Set { node: target, path, value } => tools::param_set(&node, &target, &path, &value).await,
                ParamCmd::Dump { node: target } => tools::param_dump(&node, &target).await,
            },
            Command::Service(ServiceCmd::List) => tools::service_list(&node).await,
            Command::Service(ServiceCmd::Call { name, type_name, data, timeout }) => {
                tools::service_call(&node, &name, &type_name, &data, timeout).await
            }
            Command::Record(args) => record::record(node, args).await,
            Command::Play(args) => record::play(node, args).await,
            Command::Info { .. } | Command::Interface(_) | Command::Launch { .. } | Command::Router { .. } => {
                unreachable!()
            }
        }
    })
}
