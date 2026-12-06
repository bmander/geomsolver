//! **Typed topological identifiers** (#1081): distinct newtypes for vertices, edges, faces, and
//! shells so an edge index can never be read as a face or vertex index.
use std::fmt;

macro_rules! id_type {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord,Hash)]
        pub struct $name(pub u32);

        impl $name {
            /// Construct an identifier from a zero-based table index.
            #[inline]
            pub fn new(index: usize) -> Self {
                Self(u32::try_from(index).expect("topology identifier overflow"))
            }
            /// Zero-based table index into the corresponding slice on [`super::Brep`].
            #[inline]
            pub const fn index(self) -> usize { self.0 as usize }
            /// Underlying `u32` representation.
            #[inline]
            pub const fn raw(self) -> u32 { self.0 }
        }

        impl fmt::Display for $name {
            fn fmt(&self,f: &mut fmt::Formatter<'_>) -> fmt::Result { write!(f,"{}",self.0) }
        }
    };
}

id_type!(
    /// Identifier of a [`super::Vertex`] in a [`super::Brep`].
    VertexId
);

id_type!(
    /// Identifier of an [`super::Edge`] in a [`super::Brep`].
    EdgeId
);

id_type!(
    /// Identifier of a [`super::Face`] in a [`super::Brep`].
    FaceId
);

id_type!(
    /// Identifier of a [`super::Shell`] in a [`super::Brep`].
    ShellId
);
