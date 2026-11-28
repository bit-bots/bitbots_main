//! `#[derive(Params)]` for parameter structs, see `bitbots_core::params`.
//!
//! Supported field attributes (`#[param(...)]`):
//! - `default = <expr>`: default value (otherwise `Default`-like zero, or the nested struct's defaults)
//! - `description = "..."`: description (otherwise the doc comment of the field)
//! - `min = <number>`, `max = <number>`: numeric range (also applied to list elements)
//! - `choices = ["a", "b"]`: allowed string values
//! - `read_only`: can only be set at startup

use proc_macro::TokenStream;
use quote::quote;
use syn::{
    Data, DeriveInput, Expr, ExprLit, Fields, Lit, LitStr, Meta, Token, parse_macro_input, punctuated::Punctuated,
};

#[proc_macro_derive(Params, attributes(param))]
pub fn derive_params(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    match expand(&input) {
        Ok(ts) => ts.into(),
        Err(e) => e.to_compile_error().into(),
    }
}

#[derive(Default)]
struct FieldAttrs {
    default: Option<Expr>,
    description: Option<String>,
    min: Option<Expr>,
    max: Option<Expr>,
    choices: Vec<LitStr>,
    read_only: bool,
}

fn parse_attrs(field: &syn::Field) -> syn::Result<FieldAttrs> {
    let mut attrs = FieldAttrs::default();
    let mut docs = Vec::new();
    for attr in &field.attrs {
        if attr.path().is_ident("doc") {
            if let Meta::NameValue(nv) = &attr.meta
                && let Expr::Lit(ExprLit { lit: Lit::Str(s), .. }) = &nv.value
            {
                docs.push(s.value().trim().to_string());
            }
            continue;
        }
        if !attr.path().is_ident("param") {
            continue;
        }
        let items = attr.parse_args_with(Punctuated::<Meta, Token![,]>::parse_terminated)?;
        for item in items {
            match &item {
                Meta::Path(p) if p.is_ident("read_only") => attrs.read_only = true,
                Meta::NameValue(nv) if nv.path.is_ident("default") => attrs.default = Some(nv.value.clone()),
                Meta::NameValue(nv) if nv.path.is_ident("min") => attrs.min = Some(nv.value.clone()),
                Meta::NameValue(nv) if nv.path.is_ident("max") => attrs.max = Some(nv.value.clone()),
                Meta::NameValue(nv) if nv.path.is_ident("description") => match &nv.value {
                    Expr::Lit(ExprLit { lit: Lit::Str(s), .. }) => attrs.description = Some(s.value()),
                    other => return Err(syn::Error::new_spanned(other, "description must be a string literal")),
                },
                Meta::NameValue(nv) if nv.path.is_ident("choices") => match &nv.value {
                    Expr::Array(arr) => {
                        for e in &arr.elems {
                            match e {
                                Expr::Lit(ExprLit { lit: Lit::Str(s), .. }) => attrs.choices.push(s.clone()),
                                other => return Err(syn::Error::new_spanned(other, "choices must be string literals")),
                            }
                        }
                    }
                    other => return Err(syn::Error::new_spanned(other, "choices must be an array")),
                },
                other => return Err(syn::Error::new_spanned(other, "unknown param attribute")),
            }
        }
    }
    if attrs.description.is_none() && !docs.is_empty() {
        attrs.description = Some(docs.join(" "));
    }
    Ok(attrs)
}

fn expand(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let name = &input.ident;
    let Data::Struct(data) = &input.data else {
        return Err(syn::Error::new_spanned(input, "Params can only be derived for structs"));
    };
    let Fields::Named(fields) = &data.fields else {
        return Err(syn::Error::new_spanned(input, "Params requires named fields"));
    };
    let krate = quote!(::bitbots_core::params);

    let mut defaults = Vec::new();
    let mut describes = Vec::new();
    let mut to_values = Vec::new();
    let mut from_values = Vec::new();
    for field in &fields.named {
        let ident = field.ident.as_ref().unwrap();
        let key = ident.to_string().trim_start_matches("r#").to_string();
        let ty = &field.ty;
        let attrs = parse_attrs(field)?;
        let default = match &attrs.default {
            Some(expr) => quote!(::core::convert::Into::<#ty>::into(#expr)),
            None => quote!(<#ty as #krate::ParamField>::default_value()),
        };
        defaults.push(quote!(#ident: #default));
        let description = attrs.description.unwrap_or_default();
        let min = attrs.min.map_or(quote!(None), |e| quote!(Some((#e) as f64)));
        let max = attrs.max.map_or(quote!(None), |e| quote!(Some((#e) as f64)));
        let choices = &attrs.choices;
        let read_only = attrs.read_only;
        describes.push(quote! {
            <#ty as #krate::ParamField>::describe(
                &#krate::join_path(prefix, #key),
                #krate::FieldMeta { description: #description, min: #min, max: #max, choices: &[#(#choices),*], read_only: #read_only },
                &defaults.#ident,
                out,
            );
        });
        to_values.push(quote!(map.insert(#key.to_string(), <#ty as #krate::ParamField>::to_value(&self.#ident));));
        from_values.push(quote! {
            #ident: match obj.get(#key) {
                Some(v) => <#ty as #krate::ParamField>::from_value(v).map_err(|e| format!("{}: {}", #key, e))?,
                None => defaults.#ident,
            }
        });
    }

    Ok(quote! {
        impl #krate::Params for #name {
            fn defaults() -> Self {
                Self { #(#defaults),* }
            }
            fn describe(prefix: &str, out: &mut ::std::vec::Vec<#krate::ParamDescriptor>) {
                let defaults = <Self as #krate::Params>::defaults();
                #(#describes)*
            }
            fn to_value(&self) -> #krate::Value {
                let mut map = #krate::__serde_json::Map::new();
                #(#to_values)*
                #krate::Value::Object(map)
            }
            fn from_value(v: &#krate::Value) -> ::std::result::Result<Self, String> {
                let defaults = <Self as #krate::Params>::defaults();
                let empty = #krate::__serde_json::Map::new();
                let obj = match v {
                    #krate::Value::Object(map) => map,
                    #krate::Value::Null => &empty,
                    other => return Err(format!("expected a mapping, got {}", other)),
                };
                Ok(Self { #(#from_values),* })
            }
        }

        impl ::core::default::Default for #name {
            fn default() -> Self {
                <Self as #krate::Params>::defaults()
            }
        }
    })
}
